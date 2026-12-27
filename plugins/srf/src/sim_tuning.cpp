#include "physforge_srf/sim_tuning.hpp"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

#include <srf_engine/context.hpp>
#include <srf_engine/msgs.hpp>
#include <srf_simulator/runner.hpp>

#include "physforge_srf/parameters.hpp"

namespace physforge_srf {
namespace {

using srf_engine::Json;

// "joint.wheel_left_joint.damping" → "joint.r2_wheel_left_joint.damping"
std::string named(const std::string& path, const std::string& prefix) {
  const auto dot = path.find('.');
  if (prefix.empty() || dot == std::string::npos || path.rfind("world.", 0) == 0) return path;
  return path.substr(0, dot + 1) + prefix + path.substr(dot + 1);
}

Json changes_json(const std::vector<Change>& changes) {
  Json list = Json::array();
  for (const Change& c : changes) {
    Json one = Json::object();
    one["path"] = c.path, one["before"] = c.before, one["after"] = c.after;
    list.push(std::move(one));
  }
  return list;
}

Json texts(const std::vector<std::string>& list) {
  Json out = Json::array();
  for (const std::string& text : list) out.push(text);
  return out;
}

}  // namespace

// 이력은 시뮬레이션 스레드만 만진다. 서비스를 부른 스레드는 일을 맡기고 기다린다
struct SimTuning::State {
  struct Item {
    std::string source;
    Json parameters;
    Report report;
  };
  SimTuningOptions options;
  std::vector<Item> items;

  std::mutex mutex;
  std::vector<std::function<void(srf_simulator::World&)>> jobs;  // 다음 걸음 뒤에 할 일
  bool started = false;                                          // 첫 걸음 (모형을 만드느라 길다) 이 끝났다

  Report put(srf_simulator::Physics& physics, const std::string& source, const Json& given) {
    Json parameters = given;
    Json list = Json::array();
    for (Json one : given["parameters"].as_array()) {
      one["path"] = named(one["path"].as_string(), options.prefix);
      list.push(std::move(one));
    }
    parameters["parameters"] = std::move(list);
    Report report = apply(physics, parameters);
    if (report.applied && report.changes.empty()) report.applied = false, report.error = "넣을 값이 없는 결과다";
    if (report.applied) items.push_back({source, given, report});
    return report;
  }

  // 그 사이 다른 로봇 쪽에서 바꾼 값 (world.*) 은 건드리지 않는다
  std::vector<std::string> take_back(srf_simulator::Physics& physics) {
    std::vector<std::string> notes;
    Report mine;
    for (const Change& c : items.back().report.changes) {
      if (const double now = get_parameter(physics, c.path); std::abs(now - c.after) > 1e-9 * std::max(1.0, std::abs(c.after)))
        notes.push_back(c.path + ": 넣은 뒤에 다른 곳에서 바뀌어 그대로 둠");
      else
        mine.changes.push_back(c);
    }
    revert(physics, mine);
    items.pop_back();
    return notes;
  }

  void save(std::vector<std::string>& notes) const {
    if (options.file.empty()) return;
    Json list = Json::array();
    for (const Item& item : items) {
      Json one = Json::object();
      one["source"] = item.source, one["parameters"] = item.parameters;
      list.push(std::move(one));
    }
    Json all = Json::object();
    all["format"] = "physforge_srf.applied", all["items"] = std::move(list);
    const std::filesystem::path path(options.file), draft(options.file + ".new");
    std::error_code error;
    if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path(), error);
    std::ofstream out(draft);
    out << all.dump() << '\n';
    out.close();
    if (out) std::filesystem::rename(draft, path, error);
    if (!out || error) notes.push_back("적어 두지 못했다 (다음에 켜면 처음 값이다): " + options.file);
  }

  void load(srf_simulator::World& world) {
    std::ifstream in(options.file);
    if (options.file.empty() || !in) return;
    std::stringstream text;
    text << in.rdbuf();
    const auto all = Json::parse(text.str());
    if (!all || (*all)["format"].as_string() != "physforge_srf.applied") {
      std::fprintf(stderr, "[physforge_srf] 읽지 못해 처음 값으로 켠다: %s\n", options.file.c_str());
      return;
    }
    for (const Json& item : (*all)["items"].as_array()) {
      const Report r = world.physics() != nullptr ? put(*world.physics(), item["source"].as_string(), item["parameters"]) : Report{false, "3D 물리가 없다", {}, {}};
      std::fprintf(stderr, "[physforge_srf] %s: %s\n", item["source"].as_string().c_str(), r.applied ? ("값 " + std::to_string(r.changes.size()) + "개를 다시 넣었다").c_str() : ("다시 넣지 못했다 — " + r.error).c_str());
    }
  }

  Json run(srf_simulator::World& world, const Json& request) {
    const std::string op = request["op"].as_string();
    std::vector<std::string> notes;
    std::string error;
    Json reply = Json::object();
    if (world.physics() == nullptr) {
      error = "이 시뮬에는 3D 물리가 없다";
    } else if (op == "apply") {
      Report report = put(*world.physics(), request["source"].as_string("이름 없음"), request["parameters"]);
      error = report.error, notes = report.notes;
      if (report.applied) save(notes);
    } else if (op == "revert") {
      if (items.empty()) error = "넣어 둔 값이 없다";
      else notes = take_back(*world.physics()), save(notes);
    } else if (op == "values") {
      Json list = Json::array();
      const std::string& head = options.prefix;
      for (const Parameter& p : list_parameters(*world.physics())) {
        const auto dot = p.path.find('.') + 1;
        const bool shared = p.path.rfind("world.", 0) == 0;
        if (!shared && p.path.compare(dot, head.size(), head) != 0) continue;  // 다른 로봇
        Json one = Json::object();
        one["path"] = shared ? p.path : p.path.substr(0, dot) + p.path.substr(dot + head.size()), one["value"] = p.value, one["unit"] = p.unit;
        list.push(std::move(one));
      }
      reply["values"] = std::move(list);
    } else if (op != "state") {
      error = "모르는 일: " + op;
    }
    Json applied = Json::array();
    for (const Item& item : items) {
      Json one = Json::object();
      one["source"] = item.source, one["changes"] = changes_json(item.report.changes);
      applied.push(std::move(one));
    }
    reply["ok"] = error.empty(), reply["error"] = error, reply["notes"] = texts(notes), reply["applied"] = std::move(applied);
    return reply;
  }
};

namespace {

// 맡긴 일 하나. 시뮬이 멈춰 있어 (배속 0) 시작하지 못하면 거둔다: 한참 뒤에 저절로 들어가지 않게
struct Call {
  std::mutex mutex;
  std::condition_variable changed;
  enum { waiting, running, done, dropped } step = waiting;
  Json reply;
};

}  // namespace

SimTuning::SimTuning(SimTuningOptions options) : SimPlugin({"physforge_srf.tuning", "PhysForge 값 넣기", "1.0", {}}), state_(std::make_shared<State>()) { state_->options = std::move(options); }
SimTuning::~SimTuning() { shutdown(); }

void SimTuning::initialize(srf_simulator::SimHost& host, srf_simulator::RobotSlot& robot) {
  // 걸음이 끝난 뒤에 한다: 로봇의 물리 몸은 첫 걸음에서 생긴다
  host.runner().add_listener([state = state_, first = true](srf_simulator::World& world) mutable {
    if (std::exchange(first, false)) state->load(world);
    std::vector<std::function<void(srf_simulator::World&)>> jobs;
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      jobs.swap(state->jobs), state->started = true;
    }
    for (const auto& job : jobs) job(world);
  });
  service_ = robot.context().services().create_service<srf_engine::msgs::String, srf_engine::msgs::String>(kSimService, [state = state_](const srf_engine::msgs::String& text) {
    const auto request = Json::parse(text.data);
    if (!request) throw std::invalid_argument("JSON 이 아니다");
    const std::string op = (*request)["op"].as_string();
    // 화면이 되풀이해 묻는 것은 짧게 기다린다: 부른 웹 서버가 그동안 다른 일을 못 한다
    auto patience = std::chrono::milliseconds(op == "apply" || op == "revert" ? 2000 : 300);
    const auto call = std::make_shared<Call>();
    {
      std::lock_guard<std::mutex> lock(state->mutex);
      if (!state->started) patience = std::chrono::milliseconds(2000);
      state->jobs.push_back([&state = *state, call, request = *request](srf_simulator::World& world) {
        {
          std::lock_guard<std::mutex> hold(call->mutex);
          if (call->step == Call::dropped) return;
          call->step = Call::running;
        }
        Json reply = Json::object();
        try {
          reply = state.run(world, request);
        } catch (const std::exception& e) {
          reply["ok"] = false, reply["error"] = std::string(e.what());
        }
        std::lock_guard<std::mutex> hold(call->mutex);
        call->reply = std::move(reply), call->step = Call::done;
        call->changed.notify_all();
      });
    }
    std::unique_lock<std::mutex> hold(call->mutex);
    if (!call->changed.wait_for(hold, patience, [&] { return call->step == Call::done; })) {
      if (call->step == Call::waiting) {
        call->step = Call::dropped;
        throw std::runtime_error("시뮬이 멈춰 있어 하지 못했다. 다시 돌린 뒤 하세요");
      }
      call->changed.wait(hold, [&] { return call->step == Call::done; });
    }
    return srf_engine::msgs::String{call->reply.dump()};
  });
}

void SimTuning::shutdown() { service_.destroy(); }

}  // namespace physforge_srf
