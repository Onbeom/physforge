// Sim2Real 탭을 써 보는 시뮬레이터: 팔 달린 터틀봇 하나, 늦고 끊기는 모터 보드, 녹화 스위치, 값을 넣는 곳. 앱에 다는 본보기이기도 하다
//   sim2real_simulator [--port 9000] [--errors errors.json] [--set <경로>=<값> ...] [--recordings 폴더] [--values 파일]
//   --set 은 "실물" 노릇을 할 때 답을 정해 두는 것이다: 이 시뮬로 녹화하고, --set 없이 켠 시뮬에 찾은 값을 넣어 본다
#include <pthread.h>
#include <signal.h>
#include <unistd.h>

#include <array>
#include <atomic>
#include <cstdio>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <vector>

#include <opencr_srf/sim/simulated_opencr.hpp>
#include <srf_engine/app.hpp>
#include <srf_engine/math.hpp>
#include <srf_engine/msgs.hpp>
#include <srf_engine/node.hpp>
#include <srf_engine/qos.hpp>
#include <srf_engine/time/time.hpp>
#include <srf_simulator/robots/robotis/turtlebot3_manipulation/turtlebot3_manipulation.hpp>
#include <srf_simulator/runner.hpp>
#include <srf_simulator/simulator.hpp>
#include <srf_simulator/world.hpp>
#include <srf_tf/nodes/robot_state_publisher_node.hpp>

#include "physforge_srf/parameters.hpp"
#include "physforge_srf/recorder.hpp"
#include "physforge_srf/sim_tuning.hpp"

namespace {

using namespace physforge_srf;
using Robot = srf_simulator::robots::robotis::TurtleBot3Manipulation;
using srf_engine::msgs::Twist;

void add_room(srf_simulator::World& world) {  // 네 벽이 서로 다르게 보이는 5 × 4 m 방 (srf_rehearse 와 같다)
  for (const auto& [x, y, hx, hy] : {std::array{2.7, 0.2, 0.05, 2.0}, std::array{-2.3, 0.2, 0.05, 2.0}, std::array{0.2, 2.2, 2.5, 0.05}, std::array{0.2, -1.8, 2.5, 0.05}, std::array{2.1, 1.5, 0.3, 0.2}, std::array{-1.6, -1.3, 0.15, 0.3}}) {
    srf_simulator::Wall wall;
    wall.center_x = x, wall.center_y = y, wall.half_x = hx, wall.half_y = hy, wall.height = 0.5;
    world.add_wall(wall);
  }
}

int run(int argc, char** argv) {
  int port = 9000;
  std::string error_file, recordings = "recordings_on_robot", applied = "applied_values.json";
  std::vector<std::pair<std::string, double>> values;
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string key = argv[i], value = argv[i + 1];
    if (key == "--port") port = std::stoi(value);
    else if (key == "--errors") error_file = value;
    else if (key == "--recordings") recordings = value;
    else if (key == "--values") applied = value;
    else if (const auto at = value.find('='); key == "--set" && at != std::string::npos) values.emplace_back(value.substr(0, at), std::stod(value.substr(at + 1)));
    else throw std::invalid_argument("모르는 인자: " + key);
  }
  if (argc % 2 == 0) throw std::invalid_argument("인자의 짝이 맞지 않는다");
  HardwareErrors errors;
  if (!error_file.empty()) errors = load_errors(error_file);

  sigset_t stop;  // 스레드를 만들기 전에 막아 둔다: Ctrl-C · kill 은 아래 sigwait 가 받는다
  sigemptyset(&stop);
  sigaddset(&stop, SIGINT);
  sigaddset(&stop, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &stop, nullptr);

  srf_simulator::World world;
  auto& physics = world.enable_physics();
  add_room(world);
  auto* robot = static_cast<Robot*>(world.add(std::make_unique<Robot>(), srf_engine::msgs::Pose2D{0, 0, 0}));

  srf_engine::Context::Options options;
  options.time_source = std::make_shared<srf_engine::SimulatedTimeSource>();
  options.name = options.network.name = values.empty() ? "simulator" : "robot";
  options.network.host = "127.0.0.1", options.network.port = static_cast<std::uint16_t>(port);
  srf_engine::App app(nullptr, options);
  srf_engine::Context& context = app.context();

  // 보드 · 라이다: 시뮬 장치 → 늦음과 오차 → 녹화. 실물 앱에서는 시뮬 장치 자리에 진짜 드라이버가 온다
  const Clock clock = [&world] { return world.time(); };
  opencr_srf::sim::SimulatedOpenCr sim({.noisy = false, .buzzer = {}});
  std::array<int, 2> motors{-1, -1};
  LateOpenCr late(sim, errors, clock, [&] { return motors[0] < 0 ? std::array{0.0, 0.0} : std::array{physics.data()->actuator_force[motors[0]], physics.data()->actuator_force[motors[1]]}; });
  SweepingLds sweeping(errors, "base_scan", clock);
  Recording files(clock);
  RecordingOpenCr board(late, files);
  RecordingLds lidar(sweeping, files);
  RecordingService recorder(context, files, recordings);
  SimTuning tuning({.file = applied, .prefix = {}});

  srf_engine::Node node(context, "sim2real_demo");
  std::ifstream urdf(Robot::default_urdf());
  std::stringstream description;
  description << urdf.rdbuf();
  srf_tf::RobotStatePublisherNode robot_state(context, "robot_state_publisher", {{"robot_description", description.str()}});

  std::mutex mutex;
  Twist wanted;
  double heard = -1e9;
  const auto drive = [&](const Twist& twist) {
    std::lock_guard<std::mutex> lock(mutex);
    wanted = twist, heard = context.now();
  };
  const auto from_app = node.subscribe<Twist>("cmd_vel", drive, srf_engine::QOS_COMMAND);
  const auto from_screen = node.subscribe<Twist>("cmd_vel_teleop", drive, srf_engine::QOS_COMMAND);  // 화면의 조종 패널 · 키보드

  srf_simulator::Simulator simulator(world, {.step_hz = 500.0});
  auto& slot = simulator.add_robot(*robot, app);
  simulator.add_plugin(sim, slot);
  long step = 0;
  std::atomic<bool> failed = false;
  simulator.runner().add_listener([&](srf_simulator::World&) {
    if (failed) return;
    if (step == 0) try {
      motors = {physics.actuator("wheel_left"), physics.actuator("wheel_right")};
      for (const auto& [path, value] : values) set_parameter(physics, path, value);
      if (std::string error; !physics.compile(error)) throw std::runtime_error("MuJoCo 가 받지 않는다: " + error);
    } catch (const std::exception& e) {
      std::fprintf(stderr, "--set: %s\n", e.what());
      failed = true;
      ::kill(::getpid(), SIGTERM);  // 아래 sigwait 가 받아 끈다
      return;
    }
    late.step();
    sweeping.step(world);
    if (step++ % 10 != 0) return;  // 50 Hz: SRF 앱의 제어 주기
    Twist command;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (context.now() - heard < 0.5) command = wanted;  // 끊기면 선다
    }
    board.write(command);
    board.tick();
    (void)board.consume_imu();
    const double now = context.now();
    if (auto scan = lidar.take_scan(now)) node.publish("scan", *scan, srf_engine::QOS_SENSOR_DATA);
    srf_engine::msgs::JointState joints;
    joints.header.stamp = now;
    for (const auto& [name, position] : robot->joint_positions()) joints.name.push_back(name), joints.position.push_back(position);
    node.publish("joint_states", joints, srf_engine::QOS_SENSOR_DATA);
    srf_engine::msgs::TransformStamped place;  // 화면에는 참 자리를 그린다
    place.header = {now, "odom"}, place.child_frame_id = "base_footprint";
    place.transform.translation = {robot->pose.x, robot->pose.y, 0.0}, place.transform.rotation = srf_engine::math::from_rpy(0.0, 0.0, robot->pose.theta);
    node.publish("tf", srf_engine::msgs::TFMessage{{place}}, srf_engine::QOS_DEFAULT);
  });
  simulator.add_plugin(tuning, slot);
  simulator.start();
  std::printf("켜졌다: 포트 %d. Ctrl-C 로 끈다\n", port);
  std::fflush(stdout);
  int signal = 0;
  sigwait(&stop, &signal);
  simulator.stop();
  return failed ? 2 : 0;
}

}  // namespace

int main(int argc, char** argv) {
  mju_user_warning = [](const char*) {};  // URDF 의 이름 없는 형상 경고
  try {
    return run(argc, argv);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "sim2real_simulator: %s\n", e.what());
    return 2;
  }
}
