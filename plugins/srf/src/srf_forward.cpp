// PhysForge 역계산이 부르는 바깥 계산기: SRF 시뮬레이터로 기록 구간을 다시 돌린다.
//   srf_forward --measurement <measurement.json> [--measurement ...] [--output-period 0.01] [--preroll 1.0] [--input <열> ...] [--free-delay]
// 표준 입출력 한 줄에 JSON 하나. 켜지면 먼저 {"ready": true, ...} 를 낸다.
//   → {"id": 7, "parameters": {"joint.wheel_left_joint.damping": 0.05}, "segments": ["rot_01"], "out_dir": "/tmp/eval_7"}
//   ← {"id": 7, "ok": true, "series": {"rot_01": "/tmp/eval_7/rot_01.csv"}, "seconds": 0.3}
//   → {"id": 8, "op": "describe"}   ← {"id": 8, "ok": true, "parameters": [{"path", "value", "unit"}]}
//   못 하면 ← {"id": 7, "ok": false, "error": "..."} (프로세스는 계속 산다)
// 결과 CSV: t = 기록의 시각, 열 이름 = 측정 파일의 열 이름 → 부른 쪽은 이름으로 빼면 된다.
//   바퀴 각 · 몸 자세는 시작점이 뜻이 없으므로 그 구간 실측에 가장 잘 맞는 자리에 놓는다 (평균 차이가 0).
// --input <열>: 그 열의 잰 값대로 움직이게 한다. 두 바퀴의 각 (joint_position) 만 되고 둘을 함께 준다 → 명령 · 지연 · 모터 이득과 상관없이
//   바퀴에서 몸 (반지름 · 간격 · 마찰) 만 본다. 바퀴 전류는 그렇게 돌리는 데 든 힘에서 나온다. 아직 안 잰 구간 (candidate) 은 명령대로 돌고, 잰 구간인데 표본이 모자라면 오류
// --free-delay: 명령이 늦게 먹은 시간을 구간마다 따로 맞춘다 (실물은 움직일 때마다 다르다). 답에 "delays": {"rot_01": 0.083} 이 붙는다
// 값은 parameters.hpp 의 경로 + 이 실행기만 아는 둘: command.delay (s, 주행 명령이 늦게 먹는 시간) · current.<관절>.per_torque (A/(N·m))
// shortcut: 로봇은 TurtleBot3Manipulation 하나, 바닥은 평면. 다른 로봇이 필요하면 --robot 으로 고르게 한다.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <list>
#include <map>
#include <memory>
#include <numbers>
#include <optional>
#include <set>
#include <sstream>
#include <stdexcept>
#include <tuple>
#include <vector>

#include <srf_engine/util/json.hpp>
#include <srf_simulator/robots/robotis/turtlebot3_manipulation/turtlebot3_manipulation.hpp>
#include <srf_simulator/world.hpp>

#include "measurement.hpp"
#include "physforge_srf/parameters.hpp"

namespace {

namespace fs = std::filesystem;
using Json = srf_engine::Json;
using Robot = srf_simulator::robots::robotis::TurtleBot3Manipulation;
using physforge_srf::Column, physforge_srf::held, physforge_srf::kNan, physforge_srf::read_series;
constexpr double kStep = 0.002;                 // srf-simulator 의 물리 걸음
constexpr double kMostSteps = 1e7;              // 한 구간의 걸음 수 (다섯 시간 반). 넘으면 시각을 잘못 적은 것이다
constexpr double kFollow = 40.0, kFollowGain = 4.0;  // --input 의 바퀴 따라가기: 각 차이 (1/s) · 속도 차이 (N·m·s/rad)
constexpr double kAverage = 0.15;                    // 바퀴 전류를 평균하는 앞뒤 폭 (s)
constexpr double kEarliest = -0.2, kLatest = 0.6;    // --free-delay 가 찾는 범위 (s). 음수는 기록 시계의 어긋남
constexpr std::array<const char*, 2> kWheels{"wheel_left_joint", "wheel_right_joint"}, kWheelMotors{"wheel_left", "wheel_right"};
constexpr std::array<const char*, 5> kArm{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
// 정지 전류 ÷ 정지 토크 (제조사 표, 12 V): 바퀴 XM430-W210 · 팔 XM430-W350
double current_per_torque(const std::string& joint) { return joint.starts_with("wheel_") ? 2.3 / 3.0 : 2.3 / 4.1; }

struct Segment {
  std::string name, use;
  double t0 = 0.0, t1 = 0.0;
  std::size_t record = 0;
};
struct Record {
  std::string name;
  std::vector<Column> inputs, outputs;
  std::array<std::optional<std::size_t>, 2> wheels;  // --input 으로 받은 바퀴 각의 자리 (outputs 안)
};

struct Options {  // 물리 명세 밖의 값
  double delay = 0.0;
  std::map<std::string, double> current_per_torque;
};

// 띄엄띄엄 잰 값을 매끈하게 잇는다. 표본마다 둘레 ±0.07초를 2차식으로 맞춰 (엔코더 한 칸의 떨림이 모터 힘으로 번지지 않게) 값과 빠르기를 얻고,
// 표본 사이는 3차식. 표본이 성기면 (4개가 안 되면) 잰 값 그대로 · 이웃 표본의 차이. 기록 밖은 끝값에서 멈춘 것으로 본다
class Track {
 public:
  explicit Track(const Column& c) : t_(c.t), q_(c.v), dq_(c.t.size()) {
    constexpr double kWindow = 0.07;
    for (std::size_t k = 0; k < t_.size(); ++k) {
      const std::size_t a = k == 0 ? 0 : k - 1, b = std::min(k + 1, t_.size() - 1);
      dq_[k] = t_[b] > t_[a] ? (c.v[b] - c.v[a]) / (t_[b] - t_[a]) : 0.0;
      std::array<double, 5> x{};  // Σ u⁰ ~ u⁴ (u = 시간 / 창)
      std::array<double, 3> y{};
      for (auto n = static_cast<std::size_t>(std::lower_bound(t_.begin(), t_.end(), t_[k] - kWindow) - t_.begin()); n < t_.size() && t_[n] <= t_[k] + kWindow; ++n) {
        const double u = (t_[n] - t_[k]) / kWindow, d = c.v[n] - c.v[k];
        for (std::size_t i = 0; i < 5; ++i) x[i] += std::pow(u, static_cast<double>(i));
        for (std::size_t i = 0; i < 3; ++i) y[i] += d * std::pow(u, static_cast<double>(i));
      }
      if (x[0] < 4.0) continue;
      const double c0 = x[2] * x[4] - x[3] * x[3], c1 = x[2] * x[3] - x[1] * x[4], c2 = x[1] * x[3] - x[2] * x[2], det = x[0] * c0 + x[1] * c1 + x[2] * c2;
      if (std::abs(det) < 1e-9) continue;
      q_[k] = c.v[k] + (c0 * y[0] + c1 * y[1] + c2 * y[2]) / det;
      dq_[k] = (c1 * y[0] + (x[0] * x[4] - x[2] * x[2]) * y[1] + (x[1] * x[2] - x[0] * x[3]) * y[2]) / det / kWindow;
    }
  }
  [[nodiscard]] std::array<double, 2> at(double t) const {  // 값, 빠르기
    const auto k = static_cast<std::size_t>(std::upper_bound(t_.begin(), t_.end(), t) - t_.begin());
    if (k == 0) return {q_.front(), 0.0};
    if (k == t_.size()) return {q_.back(), 0.0};
    const double h = t_[k] - t_[k - 1], u = (t - t_[k - 1]) / h, m0 = dq_[k - 1] * h, m1 = dq_[k] * h, d = q_[k] - q_[k - 1];
    const double c2 = 3.0 * d - 2.0 * m0 - m1, c3 = m0 + m1 - 2.0 * d;
    return {q_[k - 1] + u * (m0 + u * (c2 + u * c3)), (m0 + u * (2.0 * c2 + 3.0 * u * c3)) / h};
  }

 private:
  const std::vector<double>& t_;
  std::vector<double> q_, dq_;
};

class Forward {
 public:
  Forward(const std::vector<std::string>& files, double period, double preroll, const std::vector<std::string>& driven, bool free_delay) : period_(period), preroll_(preroll), free_delay_(free_delay) {
    for (const std::string& file : files) {
      const Json json = physforge_srf::read_measurement(file);
      Record record{json["name"].as_string(), {}, {}, {}};
      for (const Json& series : json["series"].as_array()) {
        auto columns = read_series(fs::path(file).parent_path(), series);
        auto& to = series["role"].as_string() == "input" ? record.inputs : record.outputs;
        std::move(columns.begin(), columns.end(), std::back_inserter(to));
      }
      for (const Json& s : json["segments"].as_array())
        if (s["use"].as_string() != "ignore") {  // 안 쓰는 구간은 이름도 세지 않는다 (PhysForge 도 그렇게 부른다)
          segments_.push_back({s["name"].as_string(), s["use"].as_string("fit"), s["t0"].as_double(kNan), s["t1"].as_double(kNan), records_.size()});
          if (const Segment& one = segments_.back(); !(one.t0 > -1e10 && one.t1 < 1e10 && one.t1 > one.t0 && one.t1 - one.t0 + preroll < kMostSteps * kStep)) throw std::invalid_argument("구간의 처음 · 끝 시각이 틀렸다 (한 구간은 다섯 시간까지): " + record.name + "/" + one.name);
        }
      for (const std::string& name : driven)
        for (std::size_t i = 0; i < record.outputs.size(); ++i)
          if (const Column& c = record.outputs[i]; name == c.key || name == record.name + "/" + c.key) {
            const auto wheel = std::find(kWheels.begin(), kWheels.end(), c.target);
            if (c.quantity != "joint_position" || wheel == kWheels.end()) throw std::invalid_argument("--input 은 바퀴 각만 된다: " + name);
            record.wheels[static_cast<std::size_t>(wheel - kWheels.begin())] = i;
          }
      if (record.wheels[0].has_value() != record.wheels[1].has_value()) throw std::invalid_argument("--input 은 두 바퀴를 함께 준다: " + record.name);
      records_.push_back(std::move(record));
    }
    for (const std::string& name : driven)
      if (std::none_of(records_.begin(), records_.end(), [&](const Record& r) { return std::any_of(r.outputs.begin(), r.outputs.end(), [&](const Column& c) { return name == c.key || name == r.name + "/" + c.key; }); }))
        throw std::invalid_argument("--input 의 열이 기록에 없다: " + name);
  }

  Json hello() {
    auto [world, robot] = make_world({});
    Json out = Json::object(), segments = Json::array(), unknown = Json::array();
    for (const Segment& s : segments_) {
      Json j = Json::object();
      j["record"] = records_[s.record].name;
      j["name"] = s.name;
      j["use"] = s.use;
      segments.push(std::move(j));
    }
    for (const Record& r : records_)
      for (const auto* list : {&r.inputs, &r.outputs})
        for (const Column& c : *list)
          if (list == &r.inputs ? !known_input(c) : !reader(*world, c)) unknown.push(r.name + "/" + c.key);
    out["ready"] = true;
    out["program"] = "srf_forward";
    out["engine"] = std::string("MuJoCo ") + mj_versionString();
    out["segments"] = std::move(segments);
    out["unsupported_columns"] = std::move(unknown);  // 시뮬이 만들지 못하는 열 (비교에서 뺀다)
    return out;
  }

  Json answer(const Json& request) {
    const auto start = std::chrono::steady_clock::now();
    Json out = Json::object();
    out["id"] = request["id"];
    try {
      if (const std::string op = request["op"].as_string("evaluate"); op == "describe") {
        out["ok"] = true;
        out["parameters"] = describe();
        return out;
      } else if (op != "evaluate") {
        throw std::invalid_argument("모르는 op: " + op);
      }
      const fs::path folder = request["out_dir"].as_string();
      if (folder.empty()) throw std::invalid_argument("out_dir 가 없다");
      fs::create_directories(folder);
      Json series = Json::object(), delays = Json::object();
      Stages& stages = stages_for(request["parameters"]);
      for (const Json& name : request["segments"].as_array()) {
        std::string file = name.as_string();
        std::replace(file.begin(), file.end(), '/', '_');
        const fs::path path = folder / (file + ".csv");
        const double delay = run(find_segment(name.as_string()), request["parameters"], path, stages);
        if (free_delay_) delays[name.as_string()] = delay;
        series[name.as_string()] = path.string();
      }
      out["ok"] = true;
      out["series"] = std::move(series);
      if (free_delay_) out["delays"] = std::move(delays);
      out["seconds"] = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    } catch (const std::exception& e) {
      made_.clear();  // 하다 만 시뮬은 다시 쓰지 않는다
      out = Json::object();
      out["id"] = request["id"];
      out["ok"] = false;
      out["error"] = std::string(e.what());
    }
    return out;
  }

 private:
  using Reader = std::function<double()>;

  static bool known_input(const Column& c) {
    return (c.quantity == "body_velocity_command" && (c.axis == "x" || c.axis == "yaw")) || (c.quantity == "joint_position_command" && arm_index(c.target));
  }
  static std::optional<std::size_t> arm_index(const std::string& joint) {
    const auto it = std::find(kArm.begin(), kArm.end(), joint);
    return it == kArm.end() ? std::nullopt : std::optional<std::size_t>(it - kArm.begin());
  }

  // "구간" 또는 "기록/구간" (기록이 여럿이라 이름이 겹칠 때)
  const Segment& find_segment(const std::string& name) const {
    const Segment* found = nullptr;
    for (const Segment& s : segments_) {
      if (name != s.name && name != records_[s.record].name + "/" + s.name) continue;
      if (found != nullptr) throw std::invalid_argument("같은 이름의 구간이 여럿이다 (기록/구간 으로 부른다): " + name);
      found = &s;
    }
    if (found == nullptr) throw std::invalid_argument("모르는 구간: " + name);
    return *found;
  }

  std::pair<std::unique_ptr<srf_simulator::World>, Robot*> make_world(const Json& parameters, Options* options = nullptr) const {
    auto world = std::make_unique<srf_simulator::World>();
    auto& physics = world->enable_physics(kStep);
    // SRDF 를 비워 팔의 자기 충돌 검사를 끈다: 실물이 실제로 있던 자세가 먼저다 (접은 팔이 모형에서는 몸에 닿기도 한다)
    auto* robot = static_cast<Robot*>(world->add(std::make_unique<Robot>(false, std::nullopt, Robot::default_urdf(), ""), srf_engine::msgs::Pose2D{0, 0, 0}));
    robot->set_manual_arm(false);
    world->step(kStep);  // 로봇이 물리에 붙는다
    for (const auto& [path, value] : parameters.as_object()) {
      if (!value.is_number()) throw std::invalid_argument("숫자가 아니다: " + path);
      const double v = value.as_double();
      const bool delay = path == "command.delay", current = path.rfind("current.", 0) == 0 && path.size() > 19 && path.ends_with(".per_torque");
      if (!delay && !current) {
        physforge_srf::set_parameter(physics, path, v);
      } else if (!std::isfinite(v) || v < 0.0) {
        throw std::invalid_argument("못 쓰는 값: " + path);
      } else if (options != nullptr) {
        (delay ? options->delay : options->current_per_torque[path.substr(8, path.size() - 19)]) = v;
      }
    }
    if (std::string error; !physics.compile(error)) throw std::invalid_argument("MuJoCo 가 받지 않는다: " + error);
    return {std::move(world), robot};
  }

  Json describe() const {
    auto [world, robot] = make_world({});
    auto list = physforge_srf::list_parameters(*world->physics());
    list.push_back({"command.delay", 0.0, "s"});
    for (const Record& r : records_)
      for (const Column& c : r.outputs)
        if (const std::string path = "current." + c.target + ".per_torque"; c.quantity == "motor_current" && reader(*world, c) && std::none_of(list.begin(), list.end(), [&](const auto& p) { return p.path == path; }))
          list.push_back({path, current_per_torque(c.target), "A/(N*m)"});
    Json out = Json::array();
    for (const auto& p : list) {
      Json j = Json::object();
      j["path"] = p.path;
      j["value"] = p.value;
      j["unit"] = p.unit;
      out.push(std::move(j));
    }
    return out;
  }

  // 그 열에 해당하는 시뮬 값을 읽는 함수 (못 만들면 빈 함수). 몸 자세는 run 이 따로 다룬다
  static Reader reader(srf_simulator::World& world, const Column& c, const Options& options = {}) {
    const auto& physics = *world.physics();
    const mjModel* m = physics.model();
    const mjData* d = physics.data();
    const int j = physics.joint(c.target);
    if (c.quantity == "joint_position" && j >= 0) return [d, a = m->jnt_qposadr[j]] { return d->qpos[a]; };
    if (c.quantity == "joint_velocity" && j >= 0) return [d, a = m->jnt_dofadr[j]] { return d->qvel[a]; };
    if ((c.quantity == "joint_torque" || c.quantity == "motor_current") && j >= 0 && m->jnt_type[j] == mjJNT_HINGE) {  // 직선 관절 (그리퍼) 의 힘은 N 이다. 모터 토크로 바꿀 전달비를 몰라 내지 않는다
      const auto it = options.current_per_torque.find(c.target);
      const double scale = c.quantity == "joint_torque" ? 1.0 : it != options.current_per_torque.end() ? it->second : current_per_torque(c.target);
      for (int a = 0; a < m->nu; ++a)
        if (m->actuator_trntype[a] == mjTRN_JOINT && m->actuator_trnid[2 * a] == j) return [d, a, scale] { return d->actuator_force[a] * scale; };
    }
    if ((c.quantity == "body_position" && (c.axis == "x" || c.axis == "y")) || c.quantity == "body_yaw") return [] { return kNan; };
    if (const int root = physics.body("base_footprint"); c.quantity == "body_velocity" && root >= 0) {
      const mjtNum* v = d->qvel + m->jnt_dofadr[m->body_jntadr[root]];
      const mjtNum* q = d->qpos + m->jnt_qposadr[m->body_jntadr[root]];
      if (c.axis == "yaw") return [v] { return v[5]; };
      if (c.axis == "x") return [v, q] { const double yaw = std::atan2(2 * (q[3] * q[6] + q[4] * q[5]), 1 - 2 * (q[5] * q[5] + q[6] * q[6])); return v[0] * std::cos(yaw) + v[1] * std::sin(yaw); };
    }
    return {};
  }

  struct Stage {  // 같은 값으로 만든 시뮬 하나
    std::unique_ptr<srf_simulator::World> world;
    Robot* robot = nullptr;
    Options options;
    std::vector<double> start;
  };
  using Stages = std::array<Stage, 2>;  // 명령대로 도는 것 · 잰 바퀴대로 도는 것

  // 역계산은 같은 값으로 구간을 하나씩 물어 온다 → 최근에 쓴 값 몇 개의 시뮬을 두었다가 다시 쓴다
  Stages& stages_for(const Json& parameters) {
    const std::string key = parameters.dump();
    const auto it = std::find_if(made_.begin(), made_.end(), [&](const auto& m) { return m.first == key; });
    if (it != made_.end()) {
      made_.splice(made_.begin(), made_, it);
    } else {
      made_.emplace_front(key, Stages{});
      if (made_.size() > 3) made_.pop_back();
    }
    return made_.front().second;
  }
  // 구간 하나를 돌려 CSV 로 쓴다. 돌려주는 것: 명령이 늦게 먹은 시간
  double run(const Segment& segment, const Json& parameters, const fs::path& file, Stages& stages) const {
    const Record& record = records_[segment.record];
    const long every = std::lround(period_ / kStep);  // 몇 걸음마다 한 줄
    const double spacing = static_cast<double>(every) * kStep, begin = segment.t0 - std::ceil(preroll_ / spacing - 1e-6) * spacing;  // 구간 첫 순간에 줄이 하나 놓이게

    std::vector<Track> wheels;  // 잰 대로 돌릴 바퀴 (비어 있으면 명령대로)
    if (record.wheels[0] && segment.use != "candidate")
      for (const auto& i : record.wheels) {
        const Column& c = record.outputs[*i];
        if (std::upper_bound(c.t.begin(), c.t.end(), segment.t1) - std::lower_bound(c.t.begin(), c.t.end(), segment.t0) < 4) throw std::runtime_error("잰 바퀴 각이 4개가 안 되는 구간이다: " + record.name + "/" + segment.name);
        wheels.emplace_back(c);
      }
    Stage& stage = stages[wheels.empty() ? 0 : 1];
    if (!stage.world) std::tie(stage.world, stage.robot) = make_world(parameters, &stage.options);
    srf_simulator::World* world = stage.world.get();
    Robot* robot = stage.robot;
    const Options& options = stage.options;
    auto& physics = *world->physics();
    if (!wheels.empty() && stage.start.empty()) {
      for (const char* motor : kWheelMotors)
        for (const auto& [field, value] : {std::pair{"kv", kFollowGain}, std::pair{"lag", 0.0}, std::pair{"force", 20.0}}) physforge_srf::set_parameter(physics, std::string("actuator.") + motor + "." + field, value);
      if (std::string error; !physics.compile(error)) throw std::runtime_error("MuJoCo 가 받지 않는다: " + error);
    }

    // 모형 만들기가 한 구간을 돌리는 것만큼 걸린다 → 같은 값의 구간들은 하나를 처음 상태로 되돌려 쓴다
    mjData* data = physics.data();
    if (stage.start.empty()) stage.start.assign(data->qpos, data->qpos + physics.model()->nq);
    Robot::Joints home{};  // 팔이 목표로 가던 자리 · 속도는 로봇 객체 안에 남는다: 처음 자세를 목표로 넉넉한 시간을 한 번에 주어 거기 선 것으로 만든다
    for (std::size_t i = 0; i < home.size(); ++i)
      if (const int j = physics.joint(kArm[i]); j >= 0) home[i] = stage.start[static_cast<std::size_t>(physics.model()->jnt_qposadr[j])];
    robot->set_controller_arm_target(home);
    robot->arm().tick(&physics, 10.0);
    mj_resetData(physics.model(), data);
    std::copy(stage.start.begin(), stage.start.end(), data->qpos);
    mj_forward(physics.model(), data);
    robot->set_command({});  // 앞 구간의 마지막 명령을 지운다

    // 팔 시작 자세: 그때 살아 있던 명령, 없으면 첫 실측 자세
    Robot::Joints arm{};
    const auto arm_command = [&](double t) {
      for (const Column& c : record.inputs)
        if (const auto i = arm_index(c.target); i && c.quantity == "joint_position_command")
          if (const double v = held(c, t); std::isfinite(v)) arm[*i] = v;
      robot->set_controller_arm_target(arm);
    };
    for (const Column& c : record.outputs)
      if (const auto i = arm_index(c.target); i && c.quantity == "joint_position")
        if (const auto it = std::lower_bound(c.t.begin(), c.t.end(), begin); it != c.t.end()) arm[*i] = c.v[static_cast<std::size_t>(it - c.t.begin())];
    arm_command(begin);
    for (double t = 0.0, still = 0.0; still < 0.3; t += kStep) {  // 팔이 자세를 잡고 차체가 가라앉을 때까지
      world->step(kStep);
      double fastest = 0.0;
      for (int i = 0; i < physics.model()->nv; ++i) fastest = std::max(fastest, std::abs(physics.data()->qvel[i]));
      still = fastest < 0.01 ? still + kStep : 0.0;
      if (t > 10.0) throw std::runtime_error("시작 자세에서 멈추지 않는다 (10초)");
    }

    // 명령을 다시 준다. preroll 만큼 먼저 시작해 구간 첫 순간의 속도를 맞춘다
    std::vector<Reader> readers;
    for (const Column& c : record.outputs) readers.push_back(reader(*world, c, options));
    std::vector<double> time;
    std::vector<std::vector<double>> values(record.outputs.size());
    std::vector<std::array<double, 3>> pose;  // x, y, 이어진 yaw
    double yaw = 0.0, last = robot->pose.theta;
    const bool shifting = free_delay_ && wheels.empty();
    const auto steps = static_cast<long>(std::ceil((segment.t1 - (shifting ? kEarliest : 0.0) - begin) / kStep - 1e-6));  // 마지막 줄은 구간 끝이거나 그 뒤
    std::array<const mjtNum*, 2> turned{};
    std::array<double, 2> from_angle{};
    for (std::size_t i = 0; i < 2; ++i) {
      turned[i] = physics.data()->qpos + physics.model()->jnt_qposadr[physics.joint(kWheels[i])];
      from_angle[i] = *turned[i];
    }
    for (long n = 0; n <= steps; ++n) {
      const double t = begin + static_cast<double>(n) * kStep;
      srf_engine::msgs::Twist twist;
      for (const Column& c : record.inputs) {
        if (c.quantity != "body_velocity_command" || !known_input(c)) continue;
        const double v = held(c, t - options.delay);
        if (std::isfinite(v)) (c.axis == "yaw" ? twist.angular.z : twist.linear.x) = v;
      }
      if (!wheels.empty()) {  // 잰 바퀴 각을 따라가는 속도 → 로봇이 그 바퀴 속도로 되돌려 쓰는 몸 속도
        std::array<double, 2> speed{};
        for (std::size_t i = 0; i < 2; ++i) {
          const auto [q, dq] = wheels[i].at(t);
          speed[i] = dq + kFollow * (q - wheels[i].at(begin)[0] - (*turned[i] - from_angle[i]));
        }
        twist.linear.x = Robot::kWheelRadius * (speed[0] + speed[1]) / 2.0;
        twist.angular.z = Robot::kWheelRadius * (speed[1] - speed[0]) / Robot::kWheelSeparation;
      }
      robot->set_command(twist);
      arm_command(t);
      yaw += std::remainder(robot->pose.theta - last, 2.0 * std::numbers::pi);
      last = robot->pose.theta;
      if (n % every == 0 || n == steps) {
        time.push_back(t);
        pose.push_back({robot->pose.x, robot->pose.y, yaw});
        for (std::size_t i = 0; i < readers.size(); ++i) values[i].push_back(readers[i] ? readers[i]() : kNan);
      }
      world->step(kStep);
    }

    // 바퀴 전류는 앞뒤 0.15초의 평균으로 낸다 (변환기가 적는 것과 같은 셈). 순간값은 엔코더 떨림 · 접촉의 떨림이 커서 견줄 수 없다
    for (std::size_t i = 0; i < readers.size(); ++i) {
      if (const Column& c = record.outputs[i]; c.quantity != "motor_current" || !c.target.starts_with("wheel_")) continue;
      const auto half = static_cast<std::size_t>(std::lround(kAverage / spacing));
      std::vector<double> total(1, 0.0);
      for (const double v : values[i]) total.push_back(total.back() + v);
      for (std::size_t k = 0; k < values[i].size(); ++k) {
        const std::size_t a = k < half ? 0 : k - half, b = std::min(k + half + 1, values[i].size());
        values[i][k] = (total[b] - total[a]) / static_cast<double>(b - a);
      }
    }

    // 이 구간의 지연: 명령이 δ 늦게 먹으면 움직임이 통째로 δ 늦는다 → 다시 돌리지 않고 시각만 옮겨 관절 각이 가장 잘 맞는 δ 를 찾는다
    double shift = 0.0;
    if (shifting) {
      const auto mismatch = [&](double delta) {
        double total = 0.0;
        for (std::size_t i = 0; i < readers.size(); ++i) {
          const Column& c = record.outputs[i];
          if (c.quantity != "joint_position" || !readers[i]) continue;
          if (const auto [low, high] = std::minmax_element(values[i].begin(), values[i].end()); *high - *low < 0.05) continue;  // 안 움직인 관절
          double sum = 0.0, square = 0.0;
          long count = 0;
          for (auto k = static_cast<std::size_t>(std::lower_bound(c.t.begin(), c.t.end(), segment.t0) - c.t.begin()); k < c.t.size() && c.t[k] <= segment.t1; ++k, ++count) {
            const double at = c.t[k] - delta;
            const auto n = std::clamp<std::size_t>(static_cast<std::size_t>(std::upper_bound(time.begin(), time.end(), at) - time.begin()), 1, time.size() - 1);
            const double w = std::clamp((at - time[n - 1]) / (time[n] - time[n - 1]), 0.0, 1.0), e = c.v[k] - (values[i][n - 1] * (1.0 - w) + values[i][n] * w);
            sum += e;
            square += e * e;
          }
          if (count > 0) total += square - sum * sum / static_cast<double>(count);
        }
        return total;
      };
      const double latest = std::min(kLatest, preroll_);
      double step = 0.02, best = mismatch(0.0);
      for (double delta = kEarliest; delta <= latest; delta += step)
        if (const double m = mismatch(delta); m < best) best = m, shift = delta;
      for (step = 0.01; step > 2e-4; step /= 2.0)
        for (const double delta : {shift - step, shift + step})
          if (const double m = delta >= kEarliest && delta <= latest ? mismatch(delta) : best; m < best) best = m, shift = delta;
      for (double& at : time) at += shift;
    }

    // 시작점이 뜻이 없는 값 (바퀴 각 · 몸 자세) 은 그 구간 실측 전체에 가장 잘 맞게 놓는다.
    //   첫 표본 하나에 맞추면 그 표본의 잡음이 구간 전체의 오차가 된다
    const auto offset = [&](const Column& c, const auto& sim) -> std::optional<double> {  // 평균 (실측 − 시뮬), 표본이 없으면 빈 값
      double sum = 0.0;
      std::size_t count = 0;
      for (auto k = static_cast<std::size_t>(std::lower_bound(c.t.begin(), c.t.end(), segment.t0) - c.t.begin()); k < c.t.size() && c.t[k] <= segment.t1; ++k, ++count) {
        const auto n = std::clamp<std::size_t>(static_cast<std::size_t>(std::upper_bound(time.begin(), time.end(), c.t[k]) - time.begin()), 1, time.size() - 1);
        const double w = std::clamp((c.t[k] - time[n - 1]) / (time[n] - time[n - 1]), 0.0, 1.0);
        sum += c.v[k] - (sim(n - 1) * (1.0 - w) + sim(n) * w);
      }
      return count ? std::optional(sum / static_cast<double>(count)) : std::nullopt;
    };
    const auto start = static_cast<std::size_t>(std::lower_bound(time.begin(), time.end(), segment.t0 - 1e-6) - time.begin());
    const std::array<double, 3> from = pose[start];
    double turn = 0.0;  // 시뮬의 구간 첫 방향 → 실측 좌표의 방향
    for (const Column& c : record.outputs)
      if (c.quantity == "body_yaw") turn = offset(c, [&](std::size_t k) { return pose[k][2] - from[2]; }).value_or(0.0);
    const double first = from[2] + last - yaw, c0 = std::cos(turn - first), s0 = std::sin(turn - first);  // last − yaw = yaw 가 0 일 때의 방향
    for (std::size_t i = 0; i < record.outputs.size(); ++i) {
      const Column& c = record.outputs[i];
      std::vector<double>& v = values[i];
      const bool body = c.quantity == "body_position";
      for (std::size_t k = 0; k < pose.size(); ++k) {
        const double dx = pose[k][0] - from[0], dy = pose[k][1] - from[1];
        if (c.quantity == "body_yaw") v[k] = turn + pose[k][2] - from[2];
        if (body) v[k] = c.axis == "y" ? s0 * dx + c0 * dy : c0 * dx - s0 * dy;
      }
      if (const int j = physics.joint(c.target); body || (c.quantity == "joint_position" && j >= 0 && physics.model()->jnt_limited[j] == 0))
        if (const auto move = offset(c, [&](std::size_t k) { return v[k]; }))
          for (double& x : v) x += *move;
    }

    std::ofstream out(file);
    out.precision(10);
    out << 't';
    for (std::size_t i = 0; i < readers.size(); ++i)
      if (readers[i]) out << ',' << record.outputs[i].key;
    out << '\n';
    for (std::size_t k = 0; k < time.size(); ++k) {
      if (time[k] < segment.t0 - (shifting ? period_ : 1e-6) || time[k] > segment.t1 + period_) continue;  // 시각을 옮겼으면 양 끝에 한 줄씩 더 (끝 표본도 사이값으로 읽게)
      out << std::fixed << time[k] << std::defaultfloat;
      for (std::size_t i = 0; i < readers.size(); ++i)
        if (readers[i]) out << ',' << values[i][k];
      out << '\n';
    }
    out.close();
    if (!out) throw std::runtime_error("쓰지 못했다: " + file.string());
    return options.delay + shift;
  }

  double period_, preroll_;
  bool free_delay_;
  std::vector<Record> records_;
  std::vector<Segment> segments_;
  std::list<std::pair<std::string, Stages>> made_;
};

}  // namespace

int main(int argc, char** argv) {
  // MuJoCo 는 경고를 표준 출력에 쓴다 → 한 줄 JSON 과 섞이지 않게 표준 오류로, 같은 말은 한 번만
  mju_user_warning = [](const char* message) {
    static std::set<std::string> seen;
    if (seen.insert(message).second) std::cerr << "MuJoCo: " << message << std::endl;
  };
  try {
    std::vector<std::string> files, driven;
    double period = 0.01, preroll = 1.0;
    bool free_delay = false;
    for (int i = 1; i < argc; i += 2) {
      const std::string key = argv[i];
      if (key == "--free-delay") {
        free_delay = true;
        --i;
        continue;
      }
      if (i + 1 >= argc) throw std::invalid_argument("값이 없다: " + key);
      if (key == "--measurement") files.emplace_back(argv[i + 1]);
      else if (key == "--output-period") period = std::stod(argv[i + 1]);
      else if (key == "--preroll") preroll = std::stod(argv[i + 1]);
      else if (key == "--input") driven.emplace_back(argv[i + 1]);
      else throw std::invalid_argument("모르는 인자: " + key);
    }
    if (files.empty() || !(period >= kStep && period <= 1.0) || !(preroll >= 0.0)) throw std::invalid_argument("쓰는 법: srf_forward --measurement <measurement.json> [--measurement ...] [--output-period 0.01 (0.002 ~ 1초)] [--preroll 1.0] [--input <열> ...] [--free-delay]");
    Forward forward(files, period, preroll, driven, free_delay);
    std::cout << forward.hello().dump() << std::endl;
    for (std::string line; std::getline(std::cin, line);) {
      if (line.find_first_not_of(" \t\r") == std::string::npos) continue;
      const auto request = Json::parse(line);
      Json bad = Json::object();
      if (!request) {
        bad["ok"] = false;
        bad["error"] = "JSON 한 줄이 아니다";
      }
      std::cout << (request ? forward.answer(*request) : bad).dump() << std::endl;
    }
  } catch (const std::exception& e) {
    std::cerr << "srf_forward: " << e.what() << std::endl;
    return 2;  // PhysForge 와 같은 뜻: 입력 오류
  }
  return 0;
}
