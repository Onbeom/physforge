#include "physforge_srf/hardware_errors.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <initializer_list>
#include <limits>
#include <numbers>
#include <sstream>
#include <stdexcept>

#include <srf_engine/math.hpp>

namespace physforge_srf {
namespace {

using srf_engine::Json;

double normal(std::mt19937& rng) { return std::normal_distribution<double>(0.0, 1.0)(rng); }

void only(const Json& json, const std::string& where, std::initializer_list<const char*> names) {
  for (const auto& [key, value] : json.as_object())
    if (key != "note" && std::none_of(names.begin(), names.end(), [&, &name = key](const char* n) { return name == n; })) throw std::invalid_argument("모르는 이름: " + where + key);
}

void read(const Json& json, const char* name, double& out, double low = 0.0) {
  const Json& v = json[name];
  if (v.is_null()) return;
  if (!v.is_number() || !std::isfinite(v.as_double()) || v.as_double() < low) throw std::invalid_argument(std::string("못 쓰는 값: ") + name);
  out = v.as_double();
}

void read(const Json& json, const char* name, Spread& out, double low = 0.0) {
  const Json& v = json[name];
  if (v.is_null()) return;
  std::vector<double> q;
  if (v.is_number()) q.push_back(v.as_double());
  for (const Json& x : v.as_array()) q.push_back(x.is_number() ? x.as_double() : std::numeric_limits<double>::quiet_NaN());
  if (q.empty() || !std::is_sorted(q.begin(), q.end()) || std::any_of(q.begin(), q.end(), [&](double x) { return !std::isfinite(x) || x < low; }))
    throw std::invalid_argument(std::string("못 쓰는 값 (숫자 하나, 또는 작은 것부터 늘어놓은 배열): ") + name);
  out.quantiles = std::move(q);
}

void read(const Json& json, const char* name, std::vector<std::array<double, 2>>& out) {
  const Json& v = json[name];
  if (v.is_null()) return;
  out.clear();
  for (const Json& pair : v.as_array()) {
    const auto& p = pair.as_array();
    if (p.size() != 2 || !p[0].is_number() || !p[1].is_number()) throw std::invalid_argument(std::string("[수, 수] 의 배열이어야 한다: ") + name);
    out.push_back({p[0].as_double(), p[1].as_double()});
  }
}

double interpolate(const std::vector<std::array<double, 2>>& table, double x) {
  if (table.empty()) return 0.0;
  const auto it = std::upper_bound(table.begin(), table.end(), x, [](double v, const auto& row) { return v < row[0]; });
  if (it == table.begin()) return table.front()[1];
  if (it == table.end()) return table.back()[1];
  const auto& a = *(it - 1);
  const auto& b = *it;
  return a[1] + (b[1] - a[1]) * (x - a[0]) / (b[0] - a[0]);
}

}  // namespace

double Spread::at(double u) const {
  const double x = std::clamp(u, 0.0, 1.0) * static_cast<double>(quantiles.size() - 1);
  const auto i = std::min(static_cast<std::size_t>(x), quantiles.size() - 1), j = std::min(i + 1, quantiles.size() - 1);
  return quantiles[i] + (quantiles[j] - quantiles[i]) * (x - static_cast<double>(i));
}

double Wander::at(double now, const Spread& spread, double memory, std::mt19937& rng) {
  const double keep = started_ && memory > 0.0 ? std::exp(-std::max(0.0, now - last_) / memory) : 0.0;
  x_ = keep * x_ + std::sqrt(1.0 - keep * keep) * normal(rng);
  last_ = now;
  started_ = true;
  return spread.at(0.5 * std::erfc(-x_ / std::numbers::sqrt2));  // 정규분포를 0 ~ 1 로 편 뒤 그 분위수
}

HardwareErrors read_errors(const Json& json) {
  if (json["format"].as_string() != "physforge_srf.hardware_errors") throw std::invalid_argument("physforge_srf.hardware_errors 파일이 아니다");
  constexpr double kAny = -std::numeric_limits<double>::infinity();
  HardwareErrors e;
  only(json, "", {"format", "seed", "source", "board", "lidar"});
  double seed = e.seed;
  read(json, "seed", seed);
  e.seed = static_cast<std::uint32_t>(seed);
  const Json& b = json["board"];
  only(b, "board.", {"command_delay", "feedback_delay", "delay_memory", "stalls_per_minute", "stall_length", "command_timeout", "feedback_period", "encoder_ticks", "gyro_bias", "accel_bias", "gyro_sigma",
                     "gyro_scale", "accel_sigma", "current_per_torque", "current_idle", "current_sigma"});
  read(b, "command_delay", e.board.command_delay);
  read(b, "feedback_delay", e.board.feedback_delay);
  read(b, "delay_memory", e.board.delay_memory);
  read(b, "stalls_per_minute", e.board.stalls_per_minute);
  read(b, "stall_length", e.board.stall_length);
  read(b, "command_timeout", e.board.command_timeout);
  read(b, "feedback_period", e.board.feedback_period);
  read(b, "encoder_ticks", e.board.encoder_ticks);
  read(b, "gyro_bias", e.board.gyro_bias, kAny);
  read(b, "accel_bias", e.board.accel_bias, kAny);
  read(b, "gyro_sigma", e.board.gyro_sigma);
  read(b, "gyro_scale", e.board.gyro_scale);
  read(b, "accel_sigma", e.board.accel_sigma);
  read(b, "current_per_torque", e.board.current_per_torque);
  read(b, "current_idle", e.board.current_idle);
  read(b, "current_sigma", e.board.current_sigma);
  const Json& l = json["lidar"];
  only(l, "lidar.", {"delay", "sweep", "period", "range_sigma", "dropout", "range_scale", "yaw", "blocked"});
  read(l, "delay", e.lidar.delay);
  e.lidar.sweep = l["sweep"].as_bool(e.lidar.sweep);
  read(l, "period", e.lidar.period, 0.01);
  read(l, "range_sigma", e.lidar.range_sigma);
  if (!std::is_sorted(e.lidar.range_sigma.begin(), e.lidar.range_sigma.end())) throw std::invalid_argument("range_sigma 는 가까운 거리부터 적는다");
  if (std::any_of(e.lidar.range_sigma.begin(), e.lidar.range_sigma.end(), [](const auto& r) { return !(r[0] >= 0.0 && r[1] >= 0.0); })) throw std::invalid_argument("range_sigma 의 거리 · 흩어짐은 0 이상이다");
  read(l, "dropout", e.lidar.dropout);
  if (e.lidar.dropout > 1.0) throw std::invalid_argument("dropout 은 비율이다 (0 ~ 1)");
  read(l, "range_scale", e.lidar.range_scale);
  read(l, "yaw", e.lidar.yaw, kAny);
  read(l, "blocked", e.lidar.blocked);
  return e;
}

HardwareErrors load_errors(const std::string& path) {
  std::ifstream in(path);
  std::stringstream buffer;
  buffer << in.rdbuf();
  const auto json = in ? Json::parse(buffer.str()) : std::nullopt;
  if (!json) throw std::invalid_argument("읽지 못했다: " + path);
  return read_errors(*json);
}

Stalls::Stalls(const Spread& per_minute, Spread length, std::uint32_t seed) : rng_(seed), length_(std::move(length)), per_second_(per_minute.draw(rng_) / 60.0) {}

bool Stalls::at(double now) {
  if (per_second_ <= 0.0) return false;
  if (!started_) end_ = now;
  started_ = true;
  while (now >= end_) {
    begin_ = end_ + std::exponential_distribution<double>(per_second_)(rng_);
    end_ = begin_ + length_.draw(rng_);
  }
  return now >= begin_;
}

LateOpenCr::LateOpenCr(opencr_srf::OpenCrDevice& inner, const HardwareErrors& errors, Clock clock, Torque torque)
    : OpenCrWrapper(inner), errors_(errors.board), clock_(std::move(clock)), torque_(std::move(torque)), rng_(errors.seed), stalls_(errors.board.stalls_per_minute, errors.board.stall_length, errors.seed + 1) {
  gyro_bias_ = errors_.gyro_bias.draw(rng_);
  for (double& b : accel_bias_) b = errors_.accel_bias.draw(rng_);
}

void LateOpenCr::write(const srf_engine::msgs::Twist& command) {
  std::lock_guard<std::mutex> lock(mutex_);
  const double now = clock_();
  drive_.push(now, command_late_.at(now, errors_.command_delay, errors_.delay_memory, rng_), command);
}

void LateOpenCr::write_arm(const std::array<double, 5>& position) {
  std::lock_guard<std::mutex> lock(mutex_);
  const double now = clock_();
  auto command = position;
  if (const auto* before = arm_.newest())  // 빈 칸 (그 관절은 그대로) 은 앞에 보낸 것으로 채운다: 한꺼번에 닿으면 마지막 것만 먹으므로
    for (std::size_t i = 0; i < command.size(); ++i)
      if (std::isnan(command[i])) command[i] = (*before)[i];
  arm_.push(now, command_late_.at(now, errors_.command_delay, errors_.delay_memory, rng_), command);
}

void LateOpenCr::tick() {
  inner_.tick();
  std::lock_guard<std::mutex> lock(mutex_);
  if (!stepped_) move(clock_());
}

void LateOpenCr::step() {
  std::lock_guard<std::mutex> lock(mutex_);
  stepped_ = true;
  move(clock_());
}

void LateOpenCr::move(double now) {
  const bool stalled = stalls_.at(now);
  if (stalled && !stalled_) ++stall_count_;
  stalled_ = stalled;
  if (!stalled) {  // 끊긴 동안 쌓인 것은 풀리면 마지막 것만 먹는다
    if (const auto command = drive_.take(now)) {
      inner_.write(*command);
      last_command_ = now;
      commanded_ = true;
    }
    if (const auto position = arm_.take(now)) inner_.write_arm(*position);
  }
  if (commanded_ && errors_.command_timeout > 0.0 && now - last_command_ > errors_.command_timeout) {
    inner_.write({});
    commanded_ = false;
  }
  if (now >= next_sample_) {
    next_sample_ = std::max(next_sample_ + errors_.feedback_period, now + 0.5 * errors_.feedback_period);
    feedback_.push(now, feedback_late_.at(now, errors_.feedback_delay, errors_.delay_memory, rng_), sample());
  }
  if (auto imu = inner_.consume_imu()) {
    const double turn = imu->angular_velocity.z, dt = imu_stamp_ > 0.0 ? std::max(0.0, imu->header.stamp - imu_stamp_) : 0.0;
    imu->angular_velocity.z = turn * errors_.gyro_scale + gyro_bias_ + errors_.gyro_sigma * normal(rng_);
    yaw_error_ += (imu->angular_velocity.z - turn) * dt;  // 방향은 자이로를 쌓은 것이라 오차도 쌓인다
    imu_stamp_ = imu->header.stamp;
    imu->orientation = srf_engine::math::from_yaw(srf_engine::math::yaw_of(imu->orientation) + yaw_error_);
    imu->linear_acceleration.x += accel_bias_[0] + errors_.accel_sigma * normal(rng_);
    imu->linear_acceleration.y += accel_bias_[1] + errors_.accel_sigma * normal(rng_);
    imu->linear_acceleration.z += accel_bias_[2] + errors_.accel_sigma * normal(rng_);
    imu_line_.push(now, feedback_late_.at(now, errors_.feedback_delay, errors_.delay_memory, rng_), std::move(*imu));
  }
  if (stalled) return;
  if (auto state = feedback_.take(now)) {
    state_ = std::move(*state);
    last_state_ = now;
  }
  if (auto imu = imu_line_.take(now)) imu_ = std::move(imu);
}

LateOpenCr::State LateOpenCr::sample() {
  const double tick = errors_.encoder_ticks > 0.0 ? 2.0 * std::numbers::pi / errors_.encoder_ticks : 0.0;
  const auto encoder = [&](double q) { return tick > 0.0 ? std::round(q / tick) * tick : q; };
  State s{encoder(inner_.left_position()), encoder(inner_.right_position()), inner_.left_velocity(), inner_.right_velocity(), inner_.status(), inner_.arm_status()};
  if (s.board) {
    s.board->uptime_ms = clock_() * 1e3;  // 보드가 잰 때. 시뮬 보드는 벽시계를 적어 시뮬 시각과 어긋난다
    s.board->left_position = s.left;
    s.board->right_position = s.right;
    if (torque_) {
      const auto torque = torque_();
      const auto current = [&](double t, double speed) {
        const double idle = std::abs(speed) > 0.02 ? std::copysign(errors_.current_idle, speed) : 0.0;
        return t * errors_.current_per_torque + idle + errors_.current_sigma * normal(rng_);
      };
      s.board->left_current = current(torque[0], s.left_velocity);
      s.board->right_current = current(torque[1], s.right_velocity);
    }
  }
  return s;
}

std::optional<srf_engine::msgs::Imu> LateOpenCr::consume_imu() {
  std::lock_guard<std::mutex> lock(mutex_);
  return std::exchange(imu_, std::nullopt);
}
opencr_srf::ArmStatus LateOpenCr::arm_status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_.arm;
}
double LateOpenCr::left_position() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_.left;
}
double LateOpenCr::right_position() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_.right;
}
double LateOpenCr::left_velocity() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_.left_velocity;
}
double LateOpenCr::right_velocity() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_.right_velocity;
}
std::optional<opencr_srf::BoardStatus> LateOpenCr::status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_.board;
}
double LateOpenCr::status_age() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return std::min(clock_() - last_state_, 1e9);
}
std::uint64_t LateOpenCr::stalls() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return stall_count_;
}

SweepingLds::SweepingLds(const HardwareErrors& errors, std::string body, Clock clock) : errors_(errors.lidar), body_(std::move(body)), clock_(std::move(clock)), rng_(errors.seed + 2) {}

void SweepingLds::step(const srf_simulator::World& world) {
  const auto* physics = world.physics();
  const int id = physics != nullptr && physics->model() != nullptr ? physics->body(body_) : -1;
  if (id < 0) return;
  std::lock_guard<std::mutex> lock(mutex_);
  const double now = clock_();
  if (!running_) {
    running_ = true;
    begin_ = now;
    ranges_.assign(kBeams, std::numeric_limits<float>::infinity());
  }
  const double part = (now - begin_) / errors_.period;
  const int until = part >= 1.0 - 1e-9 ? kBeams : errors_.sweep ? static_cast<int>(part * kBeams) : 0;
  if (until > done_) {
    // 실물 LDS-03 은 시계 방향으로 돌고 드라이버가 ROS 방향 (반시계) 으로 뒤집는다 → 먼저 잰 광선이 큰 각이다
    const auto pose = physics->body_pose(id);
    const double step = 2.0 * std::numbers::pi / kBeams, yaw = pose.yaw();
    std::vector<double> angles;
    for (int k = done_; k < until; ++k) angles.push_back(yaw + errors_.yaw + static_cast<double>((kBeams - k) % kBeams) * step);
    std::vector<float> hits;
    world.ray_distances(pose.x, pose.y, angles, pose.z, hits);
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    for (int k = done_; k < until; ++k) {
      const int beam = (kBeams - k) % kBeams;
      const double truth = hits[static_cast<std::size_t>(k - done_)];
      const double degree = 360.0 * beam / kBeams;
      const bool hidden = std::any_of(errors_.blocked.begin(), errors_.blocked.end(), [&](const auto& s) { return degree >= s[0] && degree <= s[1]; });
      const bool lost = uniform(rng_) < errors_.dropout;
      const double noise = normal(rng_);
      if (!std::isfinite(truth) || hidden || lost) continue;
      const double r = truth * errors_.range_scale + interpolate(errors_.range_sigma, truth) * noise;
      if (r >= lds03_srf::LdsParser::kRangeMin && r <= lds03_srf::LdsParser::kRangeMax) ranges_[static_cast<std::size_t>(beam)] = static_cast<float>(r);
    }
    done_ = until;
  }
  if (done_ < kBeams) return;
  srf_engine::msgs::LaserScan scan;
  scan.angle_min = 0.0;
  scan.angle_increment = 2.0 * std::numbers::pi / kBeams;
  scan.angle_max = 2.0 * std::numbers::pi - scan.angle_increment;
  scan.range_min = lds03_srf::LdsParser::kRangeMin;
  scan.range_max = lds03_srf::LdsParser::kRangeMax;
  scan.ranges = std::exchange(ranges_, std::vector<float>(kBeams, std::numeric_limits<float>::infinity()));
  if (connected_) line_.push(now, errors_.delay.draw(rng_), std::move(scan));
  begin_ = now;
  done_ = 0;
}

std::optional<srf_engine::msgs::LaserScan> SweepingLds::take_scan(double stamp) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto scan = line_.take(clock_());
  if (!scan) return scan;
  scan->header.stamp = stamp;  // 실물 드라이버처럼 건네받은 시각을 적는다
  ++scans_;
  last_ = clock_();
  return scan;
}

std::uint64_t SweepingLds::scans() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return scans_;
}
double SweepingLds::scan_age() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return std::min(clock_() - last_, 1e9);
}
bool SweepingLds::is_connected() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return connected_;
}
void SweepingLds::set_connected(bool on) {
  std::lock_guard<std::mutex> lock(mutex_);
  connected_ = on;
}

}  // namespace physforge_srf
