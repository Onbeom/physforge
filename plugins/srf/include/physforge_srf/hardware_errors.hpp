#pragma once

// 실물 장치의 늦음과 오차를 시뮬에 넣는다: 하드웨어 인터페이스 (OpenCrDevice · LdsDevice) 를 감싼다. SRF 쪽 코드는 고치지 않는다.
//
// 지연은 언제, 얼마나 생길지 모른다 → 값 하나가 아니라 흩어짐으로 적고, 보낼 때마다 뽑는다.
//   평소 지연: 정해진 분포 안에서 쉬지 않고 바뀐다. delay_memory 초가 지나면 앞의 지연과 상관없는 값이 된다 (실물 440번: 바로 다음 움직임의 지연도 앞 것으로 못 맞혔다)
//   끊김: 아무 때나 한동안 오가는 것이 통째로 멈춘다. 분에 몇 번인지도 켤 때마다 뽑는다 (멀쩡한 날과 나쁜 날)
// 씨앗 (seed) 이 같으면 같은 때 같은 만큼 생긴다. "언제 생겨도 되는가" 는 씨앗을 바꿔 여러 번 돌려 본다.
//
//   physforge_srf::HardwareErrors errors = physforge_srf::load_errors("errors.json");
//   physforge_srf::LateOpenCr board(simulated_opencr, errors, clock, wheel_torque);   // SimulatedOpenCr 는 noisy = false 로 (잡음을 두 번 넣지 않게)
//   physforge_srf::SweepingLds lidar(errors, "base_scan");
//   simulator.runner().add_listener([&](srf_simulator::World& w) { board.step(); lidar.step(w); });
//   Engine engine(context, &board, &lidar, ...);

#include <algorithm>
#include <array>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <vector>

#include <lds03_srf/lds03_device.hpp>
#include <opencr_srf/opencr_device.hpp>
#include <srf_engine/util/json.hpp>
#include <srf_simulator/world.hpp>

namespace physforge_srf {

// 흩어진 값. 파일에는 숫자 하나 (늘 그 값) 또는 배열로 적는다. 배열 = 작은 것부터 늘어놓은 같은 간격의 분위수: [가장 작은 값, …, 중앙, …, 가장 큰 값]
//   잰 분포를 그대로 옮기려는 것이다 (정규분포라고 우기지 않는다)
struct Spread {
  std::vector<double> quantiles{0.0};
  [[nodiscard]] double at(double u) const;  // u = 0 ~ 1
  [[nodiscard]] double draw(std::mt19937& rng) const { return at(std::uniform_real_distribution<double>(0.0, 1.0)(rng)); }
};

// 시간이 가며 바뀌는 값: 어느 때 보아도 분포는 Spread 그대로이고, memory 초보다 떨어진 두 때의 값은 거의 상관없다.
//   (보낼 때마다 따로 뽑으면 앞지르지 못하는 줄에서 늘 가장 늦은 것을 기다리게 되어 잰 분포보다 늦어진다)
class Wander {
 public:
  double at(double now, const Spread& spread, double memory, std::mt19937& rng);

 private:
  double x_ = 0.0, last_ = 0.0;
  bool started_ = false;
};

struct BoardErrors {                      // 모터 보드 (바퀴 · 팔 · IMU)
  Spread command_delay, feedback_delay;   // s. 명령이 보드에 닿을 때까지 · 상태가 돌아올 때까지
  double delay_memory = 0.3;              // s. 지연이 이만큼 지나면 딴 값이 된다 (0 = 보낼 때마다 새로)
  Spread stalls_per_minute, stall_length; // 끊김: 끊기지 않고 도는 1분에 몇 번 (켤 때 한 번 뽑는다) · 한 번에 몇 초
  double command_timeout = 0.0;           // s. 명령이 이만큼 안 오면 보드가 바퀴를 세운다 (SRF 펌웨어 0.5). 0 = 안 세움
  double feedback_period = 0.02;          // s. 보드가 상태를 보내는 간격
  double encoder_ticks = 4096.0;          // 한 바퀴의 칸. 0 = 매끈하게
  Spread gyro_bias, accel_bias;           // rad/s, m/s². 켤 때 한 번 뽑는다
  double gyro_sigma = 0.0, gyro_scale = 1.0, accel_sigma = 0.0;
  double current_per_torque = 2.3 / 3.0, current_idle = 0.0, current_sigma = 0.0;  // 바퀴 전류 (A) = 힘 × 비 + 도는 쪽으로 idle + 잡음. XM430-W210 정지 전류 ÷ 정지 토크
};

struct LidarErrors {
  Spread delay;                                       // s. 한 바퀴를 다 잰 뒤 건네받을 때까지
  bool sweep = true;                                  // 0.1초 동안 차례로 잰다 (움직이면 휜다). false = 한순간에
  double period = 0.1;
  std::vector<std::array<double, 2>> range_sigma;     // [거리, 흩어짐] m, 가까운 것부터. 사이는 이어서
  double dropout = 0.0, range_scale = 1.0, yaw = 0.0; // 빈 비율 · 거리 눈금 · 장착 방향 (rad)
  std::vector<std::array<double, 2>> blocked;         // 몸에 가린 각 [부터, 까지] 도
};

struct HardwareErrors {
  std::uint32_t seed = 1;
  BoardErrors board;
  LidarErrors lidar;
};

// 틀린 이름 · 못 쓰는 값이면 std::invalid_argument
[[nodiscard]] HardwareErrors read_errors(const srf_engine::Json& json);
[[nodiscard]] HardwareErrors load_errors(const std::string& path);

using Clock = std::function<double()>;  // 지금 시각 (s). 시뮬이면 시뮬 시각 (srf_engine::SimulatedTimeSource::now). 여러 스레드에서 부른다

// 넣은 차례대로, 저마다 늦게 나온다
template <class T>
class DelayLine {
 public:
  void push(double now, double delay, T value) {
    last_ = std::max(last_, now + delay);
    waiting_.emplace_back(last_, std::move(value));
  }
  std::optional<T> take(double now) {  // 지금까지 닿은 것 중 마지막
    std::optional<T> out;
    for (; !waiting_.empty() && waiting_.front().first <= now + 1e-9; waiting_.pop_front()) out = std::move(waiting_.front().second);
    return out;
  }
  [[nodiscard]] const T* newest() const { return waiting_.empty() ? nullptr : &waiting_.back().second; }  // 아직 안 닿은 것 중 마지막

 private:
  double last_ = -1e300;
  std::deque<std::pair<double, T>> waiting_;
};

// 아무 때나 생기는 끊김 (서로 상관없이 생긴다고 본다)
class Stalls {
 public:
  Stalls(const Spread& per_minute, Spread length, std::uint32_t seed);
  bool at(double now);  // 시각은 앞으로만 간다

 private:
  std::mt19937 rng_;
  Spread length_;
  double per_second_, begin_ = 0.0, end_ = 0.0;
  bool started_ = false;
};

// 다른 OpenCrDevice 로 그대로 넘기는 바탕. 바꿀 것만 덮어쓴다
class OpenCrWrapper : public opencr_srf::OpenCrDevice {
 public:
  explicit OpenCrWrapper(opencr_srf::OpenCrDevice& inner) : inner_(inner) {}
  void start() override { inner_.start(); }
  void stop() override { inner_.stop(); }
  void connect() override { inner_.connect(); }
  void disconnect() override { inner_.disconnect(); }
  [[nodiscard]] bool is_connected() const override { return inner_.is_connected(); }
  void write(const srf_engine::msgs::Twist& command) override { inner_.write(command); }
  void write_arm(const std::array<double, 5>& position) override { inner_.write_arm(position); }
  void set_arm_torque(bool enabled) override { inner_.set_arm_torque(enabled); }
  void set_arm_torque_joints(const std::array<int, 5>& on) override { inner_.set_arm_torque_joints(on); }
  void buzzer(int frequency_hz, int duration_ms) override { inner_.buzzer(frequency_hz, duration_ms); }
  void reboot_arm(const std::array<bool, 5>& joints) override { inner_.reboot_arm(joints); }
  void tick() override { inner_.tick(); }
  [[nodiscard]] std::optional<srf_engine::msgs::Imu> consume_imu() override { return inner_.consume_imu(); }
  [[nodiscard]] opencr_srf::ArmStatus arm_status() const override { return inner_.arm_status(); }
  [[nodiscard]] double left_position() const override { return inner_.left_position(); }
  [[nodiscard]] double right_position() const override { return inner_.right_position(); }
  [[nodiscard]] double left_velocity() const override { return inner_.left_velocity(); }
  [[nodiscard]] double right_velocity() const override { return inner_.right_velocity(); }
  [[nodiscard]] std::optional<opencr_srf::BoardStatus> status() const override { return inner_.status(); }
  [[nodiscard]] double status_age() const override { return inner_.status_age(); }
  [[nodiscard]] std::uint64_t error_count() const override { return inner_.error_count(); }
  [[nodiscard]] std::uint64_t bad_lines() const override { return inner_.bad_lines(); }
  [[nodiscard]] std::string last_error() const override { return inner_.last_error(); }
  [[nodiscard]] const std::string& port() const override { return inner_.port(); }

 protected:
  opencr_srf::OpenCrDevice& inner_;
};

// 명령과 상태가 늦고 · 흔들리고 · 끊기는 모터 보드
class LateOpenCr final : public OpenCrWrapper {
 public:
  using Torque = std::function<std::array<double, 2>()>;  // 바퀴 모터가 지금 내는 힘 (왼 · 오, N·m). 주면 바퀴 전류를 여기서 계산한다
  LateOpenCr(opencr_srf::OpenCrDevice& inner, const HardwareErrors& errors, Clock clock, Torque torque = {});

  void step();  // 시뮬레이션 스레드에서 걸음마다 부른다. 한 번도 안 부르면 (실물 보드) tick() 이 대신한다
  void write(const srf_engine::msgs::Twist& command) override;
  void write_arm(const std::array<double, 5>& position) override;
  void tick() override;
  [[nodiscard]] std::optional<srf_engine::msgs::Imu> consume_imu() override;
  [[nodiscard]] opencr_srf::ArmStatus arm_status() const override;
  [[nodiscard]] double left_position() const override;
  [[nodiscard]] double right_position() const override;
  [[nodiscard]] double left_velocity() const override;
  [[nodiscard]] double right_velocity() const override;
  [[nodiscard]] std::optional<opencr_srf::BoardStatus> status() const override;
  [[nodiscard]] double status_age() const override;
  [[nodiscard]] std::uint64_t stalls() const;  // 지금까지 끊긴 횟수

 private:
  struct State {
    double left = 0.0, right = 0.0, left_velocity = 0.0, right_velocity = 0.0;
    std::optional<opencr_srf::BoardStatus> board;
    opencr_srf::ArmStatus arm;
  };
  void move(double now);
  [[nodiscard]] State sample();

  BoardErrors errors_;
  Clock clock_;
  Torque torque_;
  std::mt19937 rng_;
  Stalls stalls_;
  mutable std::mutex mutex_;
  Wander command_late_, feedback_late_;
  DelayLine<srf_engine::msgs::Twist> drive_;
  DelayLine<std::array<double, 5>> arm_;
  DelayLine<State> feedback_;
  DelayLine<srf_engine::msgs::Imu> imu_line_;
  State state_;
  std::optional<srf_engine::msgs::Imu> imu_;
  double gyro_bias_ = 0.0, yaw_error_ = 0.0, imu_stamp_ = 0.0;
  std::array<double, 3> accel_bias_{};
  double last_command_ = 0.0, last_state_ = -1e300, next_sample_ = -1e300;
  std::uint64_t stall_count_ = 0;
  bool stalled_ = false, commanded_ = false, stepped_ = false;
};

// 도는 라이다 (LDS-03): 광선을 차례로 쏜다 → 움직이는 동안 잰 한 바퀴는 휜다. 시뮬에서만 쓴다 (SimulatedLds 대신)
class SweepingLds final : public lds03_srf::LdsDevice {
 public:
  static constexpr int kBeams = lds03_srf::LdsParser::kBeams;
  SweepingLds(const HardwareErrors& errors, std::string body, Clock clock);  // body = 라이다가 달린 몸 ("base_scan", 둘째 로봇부터 앞머리)
  void step(const srf_simulator::World& world);                             // 시뮬레이션 스레드에서 걸음마다

  void start() override { set_connected(true); }
  void stop() override { set_connected(false); }
  void connect() override { set_connected(true); }
  void disconnect() override { set_connected(false); }
  [[nodiscard]] bool is_connected() const override;
  [[nodiscard]] std::optional<srf_engine::msgs::LaserScan> take_scan(double stamp) override;
  [[nodiscard]] std::uint64_t scans() const override;
  [[nodiscard]] std::uint64_t bad_packets() const override { return 0; }
  [[nodiscard]] double scan_age() const override;
  [[nodiscard]] const std::string& port() const override { return port_; }

 private:
  void set_connected(bool on);

  LidarErrors errors_;
  std::string body_, port_ = "sim";
  Clock clock_;
  std::mt19937 rng_;
  mutable std::mutex mutex_;
  DelayLine<srf_engine::msgs::LaserScan> line_;
  std::vector<float> ranges_;
  double begin_ = 0.0, last_ = -1e300;
  int done_ = 0;
  std::uint64_t scans_ = 0;
  bool running_ = false, connected_ = true;
};

}  // namespace physforge_srf
