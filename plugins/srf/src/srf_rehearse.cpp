// 실험 계획을 시뮬 로봇으로 미리 해 본다: 늦고 끊기는 모터 보드 · 도는 라이다 · 센서 오차까지 넣고, 실물과 똑같은 기록을 남긴다.
//   srf_rehearse --plan <measurement.json> -o <기록 폴더> [--errors errors.json] [--seed 1] [--set <경로>=<값> ...]
// 쓰는 곳: 실물로 하기 전에 그 실험이 되는지 (자리가 모자라거나 넘어지지 않는지) · 그 기록으로 값이 정말 되찾아지는지 (--set 으로 답을 정해 두고)
// 기록 폴더에는 기록 장치 (recorder.hpp) 의 파일들과, 답을 맞혀 볼 truth.csv (참 자리 · 바퀴 각 · 모터 힘) 가 생긴다
#include <array>
#include <cstdio>
#include <iostream>
#include <memory>

#include <opencr_srf/sim/simulated_opencr.hpp>
#include <srf_simulator/robots/robotis/turtlebot3_manipulation/turtlebot3_manipulation.hpp>
#include <srf_simulator/world.hpp>

#include "measurement.hpp"
#include "physforge_srf/parameters.hpp"
#include "physforge_srf/recorder.hpp"

namespace {

using namespace physforge_srf;
using Robot = srf_simulator::robots::robotis::TurtleBot3Manipulation;
constexpr double kStep = 0.002, kRate = 50.0, kArmRate = 20.0;  // SRF 앱의 제어 주기 · 팔 명령 주기 (OpenCrControl)
constexpr std::array<const char*, 5> kArm{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};

void add_room(srf_simulator::World& world) {  // 5 × 4 m 방과 기둥: 라이다로 몸의 움직임을 잴 수 있게 네 벽이 서로 다르게 보인다
  for (const auto& [x, y, hx, hy] : {std::array{2.7, 0.2, 0.05, 2.0}, std::array{-2.3, 0.2, 0.05, 2.0}, std::array{0.2, 2.2, 2.5, 0.05}, std::array{0.2, -1.8, 2.5, 0.05}, std::array{2.1, 1.5, 0.3, 0.2}, std::array{-1.6, -1.3, 0.15, 0.3}}) {
    srf_simulator::Wall wall;
    wall.center_x = x, wall.center_y = y, wall.half_x = hx, wall.half_y = hy, wall.height = 0.5;
    world.add_wall(wall);
  }
}

int run(int argc, char** argv) {
  std::string plan, folder, error_file;
  std::vector<std::pair<std::string, double>> values;
  std::optional<std::uint32_t> seed;
  for (int i = 1; i + 1 < argc; i += 2) {
    const std::string key = argv[i], value = argv[i + 1];
    if (key == "--plan") plan = value;
    else if (key == "-o") folder = value;
    else if (key == "--errors") error_file = value;
    else if (key == "--seed") seed = static_cast<std::uint32_t>(std::stoul(value));
    else if (const auto at = value.find('='); key == "--set" && at != std::string::npos) values.emplace_back(value.substr(0, at), std::stod(value.substr(at + 1)));
    else throw std::invalid_argument("모르는 인자: " + key + " " + value);
  }
  if (argc % 2 == 0 || plan.empty() || folder.empty()) throw std::invalid_argument("srf_rehearse --plan <measurement.json> -o <기록 폴더> [--errors errors.json] [--seed 1] [--set <경로>=<값> ...]");

  std::vector<Column> inputs;
  const auto json = read_measurement(plan);
  for (const auto& series : json["series"].as_array())
    if (series["role"].as_string() == "input")
      for (Column& c : read_series(std::filesystem::path(plan).parent_path(), series)) inputs.push_back(std::move(c));
  double end = 0.0;
  for (const auto& s : json["segments"].as_array()) end = std::max(end, s["t1"].as_double());
  for (const Column& c : inputs) end = std::max(end, c.t.empty() ? 0.0 : c.t.back());

  HardwareErrors errors;
  if (!error_file.empty()) errors = load_errors(error_file);
  if (seed) errors.seed = *seed;

  srf_simulator::World world;
  auto& physics = world.enable_physics(kStep);
  add_room(world);
  auto* robot = static_cast<Robot*>(world.add(std::make_unique<Robot>(false, std::nullopt, Robot::default_urdf(), ""), srf_engine::msgs::Pose2D{0, 0, 0}));
  robot->set_manual_arm(false);
  world.step(kStep);
  for (const auto& [path, value] : values) set_parameter(physics, path, value);
  if (std::string error; !physics.compile(error)) throw std::invalid_argument("MuJoCo 가 받지 않는다: " + error);

  const auto goal = [&](double t) {
    std::array<double, 5> q{};
    for (const Column& c : inputs)
      if (c.quantity == "joint_position_command")
        for (std::size_t i = 0; i < q.size(); ++i)
          if (c.target == kArm[i] && !c.t.empty()) q[i] = std::isfinite(held(c, t)) ? held(c, t) : c.v.front();
    return q;
  };
  robot->set_controller_arm_target(goal(0.0));
  for (int k = 0; k < 2500; ++k) world.step(kStep);  // 시작 자세를 잡는 5초
  const double start = world.time();

  const Clock clock = [&] { return world.time() - start; };
  const std::array motors{physics.actuator("wheel_left"), physics.actuator("wheel_right")};
  const std::array joints{physics.joint("wheel_left_joint"), physics.joint("wheel_right_joint")};
  opencr_srf::sim::SimulatedOpenCr sim({.noisy = false, .buzzer = {}});
  sim.attach(*robot, robot);
  LateOpenCr late(sim, errors, clock, [&] { return std::array{physics.data()->actuator_force[motors[0]], physics.data()->actuator_force[motors[1]]}; });
  SweepingLds sweeping(errors, "base_scan", clock);
  Recording files(folder, clock);
  RecordingOpenCr board(late, files);
  RecordingLds lidar(sweeping, files);

  const auto steps = std::lround((end + 1.0) / kStep), drive = std::lround(1.0 / kRate / kStep), arm = std::lround(1.0 / kArmRate / kStep);
  double lowest = 1.0;
  for (long k = 0; k < steps; ++k) {
    const double t = clock();
    if (k % drive == 0) {
      srf_engine::msgs::Twist twist;
      for (const Column& c : inputs)
        if (const double v = held(c, t); c.quantity == "body_velocity_command" && std::isfinite(v)) (c.axis == "yaw" ? twist.angular.z : twist.linear.x) = v;
      board.write(twist);
      if (k % arm == 0) board.write_arm(goal(t));
      board.tick();
      (void)board.consume_imu();
      (void)lidar.take_scan(t);
      const auto* d = physics.data();
      const std::array row{t, robot->pose.x, robot->pose.y, robot->pose.theta, d->qpos[physics.model()->jnt_qposadr[joints[0]]], d->qpos[physics.model()->jnt_qposadr[joints[1]]], d->actuator_force[motors[0]], d->actuator_force[motors[1]]};
      files.row("truth.csv", "t,x,y,yaw,q.wheel_left_joint,q.wheel_right_joint,torque.wheel_left_joint,torque.wheel_right_joint", row.data(), row.size());
      const auto* r = d->xmat + 9 * physics.body("base_footprint");
      lowest = std::min(lowest, r[8]);
    }
    world.step(kStep);
    late.step();
    sweeping.step(world);
  }
  std::printf("%.0f초 기록, 끊김 %llu번, 가장 크게 기운 각 %.1f도\n", end + 1.0, static_cast<unsigned long long>(late.stalls()), std::acos(std::min(1.0, lowest)) * 180.0 / 3.14159265358979323846);
  if (const std::string bad = files.error(); !bad.empty()) throw std::runtime_error(bad);
  if (lowest < 0.94) throw std::runtime_error("로봇이 20도 넘게 기울었다: 이 실험은 넘어질 수 있다");
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  mju_user_warning = [](const char*) {};  // URDF 의 이름 없는 형상 경고
  try {
    return run(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << "srf_rehearse: " << e.what() << '\n';
    return 2;
  }
}
