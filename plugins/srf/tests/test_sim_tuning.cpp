// 켜진 시뮬에 값 넣기 시험: 로봇 둘이 도는 시뮬레이터에서 서비스로 넣고 · 되돌리고 · 다시 켰을 때 이어지는지
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <thread>

#include <srf_engine/app.hpp>
#include <srf_engine/msgs.hpp>
#include <srf_engine/time/time.hpp>
#include <srf_simulator/robots/robotis/turtlebot3_manipulation/turtlebot3_manipulation.hpp>
#include <srf_simulator/runner.hpp>
#include <srf_simulator/simulator.hpp>
#include <srf_simulator/world.hpp>

#include "physforge_srf/parameters.hpp"
#include "physforge_srf/sim_tuning.hpp"

using srf_engine::Json;
using Robot = srf_simulator::robots::robotis::TurtleBot3Manipulation;
static int failed = 0;
static void check(bool ok, const char* what) {
  std::printf("%s %s\n", ok ? "통과" : "실패", what);
  failed += ok ? 0 : 1;
}

namespace {

struct Bench {  // 로봇 둘 · App 둘 · 플러그인 둘
  srf_simulator::World world;
  std::shared_ptr<srf_engine::SimulatedTimeSource> time = std::make_shared<srf_engine::SimulatedTimeSource>();
  std::unique_ptr<srf_engine::App> apps[2];
  Robot* robots[2] = {};
  std::unique_ptr<physforge_srf::SimTuning> tuning[2];
  std::unique_ptr<srf_simulator::Simulator> simulator;

  explicit Bench(const std::string& file) {
    world.enable_physics();
    simulator = std::make_unique<srf_simulator::Simulator>(world);
    for (int i = 0; i < 2; ++i) {
      srf_engine::Context::Options options;
      options.time_source = time, options.name = i == 0 ? "one" : "two";
      apps[i] = std::make_unique<srf_engine::App>(nullptr, options);
      robots[i] = static_cast<Robot*>(world.add(std::make_unique<Robot>(), srf_engine::msgs::Pose2D{0.0, 1.5 * i, 0.0}));
      tuning[i] = std::make_unique<physforge_srf::SimTuning>(physforge_srf::SimTuningOptions{i == 0 ? file : std::string(), i == 0 ? "" : "r2_"});
      simulator->add_plugin(*tuning[i], simulator->add_robot(*robots[i], *apps[i]));
    }
    simulator->start();
  }
  ~Bench() { simulator.reset(); }

  Json ask(int robot, const std::string& text) {
    const auto reply = apps[robot]->context().services().call<srf_engine::msgs::String, srf_engine::msgs::String>(physforge_srf::kSimService, srf_engine::msgs::String{text});
    return Json::parse(reply.data).value();
  }
  double value(int robot, const std::string& path) {
    const Json reply = ask(robot, R"({"op":"values"})");
    for (const Json& v : reply["values"].as_array())
      if (v["path"].as_string() == path) return v["value"].as_double();
    return NAN;
  }
};

std::string result(double damping, double floor, bool accepted = true) {
  char text[700];
  std::snprintf(text, sizeof text, R"({"op":"apply","source":"시험","parameters":{"format":"physforge.parameters","accepted":%s,"parameters":[
    {"path":"joint.wheel_left_joint.damping","value":%g,"apply":true},{"path":"world.floor.friction","value":%g,"apply":true},
    {"path":"geom.wheel_left_link.radius","value":0.04,"apply":false,"verdict":"group"}]}})", accepted ? "true" : "false", damping, floor);
  return text;
}
bool near(double a, double b) { return std::abs(a - b) < 1e-9; }

}  // namespace

int main() {
  mju_user_warning = [](const char*) {};  // URDF 의 이름 없는 형상 경고
  const std::string wheel = "joint.wheel_left_joint.damping", floor = "world.floor.friction";
  const auto file = std::filesystem::temp_directory_path() / ("physforge_srf_applied_" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + "/applied.json");
  double first = 0.0, ground = 0.0;
  {
    Bench bench(file.string());
    first = bench.value(0, wheel), ground = bench.value(0, floor);
    check(std::isfinite(first) && near(first, bench.value(1, wheel)), "두 로봇의 값을 같은 이름으로 읽는다");

    Json r = bench.ask(0, result(0.08, 0.22));
    check(r["ok"].as_bool() && r["applied"].as_array().size() == 1 && r["applied"].as_array()[0]["changes"].as_array().size() == 2, "채택된 값만 넣는다");
    check(near(bench.value(0, wheel), 0.08) && near(bench.value(0, floor), 0.22) && near(bench.value(1, wheel), first), "고른 로봇만 바뀐다");
    r = bench.ask(0, result(0.5, 0.5, false));
    check(!r["ok"].as_bool() && !r["error"].as_string().empty() && near(bench.value(0, wheel), 0.08), "채택 안 된 결과는 까닭을 주고 넣지 않는다");

    r = bench.ask(1, result(0.11, 0.33));
    check(r["ok"].as_bool() && near(bench.value(1, wheel), 0.11) && near(bench.value(0, wheel), 0.08), "둘째 로봇에는 둘째 로봇의 값이 들어간다");
    r = bench.ask(0, R"({"op":"revert"})");
    check(r["ok"].as_bool() && near(bench.value(0, wheel), first) && near(bench.value(0, floor), 0.33) && r["notes"].as_array().size() == 1, "되돌릴 때 남이 나중에 바꾼 바닥은 그대로 두고 알린다");
    check(!bench.ask(0, R"({"op":"revert"})")["ok"].as_bool(), "되돌릴 것이 없으면 알린다");
    check(!bench.ask(0, R"({"op":"apply","parameters":{}})")["ok"].as_bool() && !bench.ask(0, R"({"op":"x"})")["ok"].as_bool(), "잘못된 부탁");

    bench.ask(0, result(0.07, 0.25));
    bench.ask(0, result(0.06, 0.24));
    bench.simulator->runner().set_speed(0.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    bool said = false;
    try { bench.ask(0, R"({"op":"revert"})"); } catch (const std::exception&) { said = true; }
    const auto asked = std::chrono::steady_clock::now();
    try { bench.ask(0, R"({"op":"values"})"), said = false; } catch (const std::exception&) {}
    said = said && std::chrono::steady_clock::now() - asked < std::chrono::seconds(1);  // 되풀이해 묻는 것은 오래 붙들지 않는다
    bench.simulator->runner().set_speed(1.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    check(said && near(bench.value(0, wheel), 0.06), "멈춘 시뮬에 부탁하면 알리고, 다시 돌려도 뒤늦게 하지 않는다");
  }
  {
    Bench bench(file.string());
    check(near(bench.value(0, wheel), 0.06) && near(bench.value(0, floor), 0.24) && near(bench.value(1, wheel), first), "다시 켜면 넣어 둔 값으로 시작한다");
    bench.ask(0, R"({"op":"revert"})");
    bench.ask(0, R"({"op":"revert"})");
    check(near(bench.value(0, wheel), first) && near(bench.value(0, floor), ground), "모두 되돌리면 처음 값이다");
  }
  {
    Bench bench(file.string());
    check(near(bench.value(0, wheel), first) && bench.ask(0, R"({"op":"state"})")["applied"].as_array().empty(), "되돌린 것은 다시 켜도 없다");
  }
  std::filesystem::remove_all(file.parent_path());
  std::printf(failed == 0 ? "모두 통과\n" : "%d개 실패\n", failed);
  return failed == 0 ? 0 : 1;
}
