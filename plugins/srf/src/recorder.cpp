#include "physforge_srf/recorder.hpp"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <utility>

#include <srf_engine/context.hpp>
#include <srf_engine/math.hpp>
#include <srf_engine/msgs.hpp>
#include <srf_engine/util/json.hpp>

namespace physforge_srf {
namespace {

// 링크는 따라가지 않고 연다. "링크인가" 를 본 다음 여는 것은 그 사이에 바뀔 수 있으므로 여는 일에 맡긴다 (/dev/shm 은 누구나 쓸 수 있다)
struct Opened {
  int fd = -1;
  Opened(int at, const std::string& name, int how) : fd(::openat(at, name.c_str(), how | O_NOFOLLOW | O_CLOEXEC, 0644)) {}
  ~Opened() {
    if (fd >= 0) ::close(fd);
  }
  Opened(const Opened&) = delete;
  Opened& operator=(const Opened&) = delete;
  int keep() { return std::exchange(fd, -1); }
  [[nodiscard]] bool regular() const {
    struct stat s{};
    return fd >= 0 && ::fstat(fd, &s) == 0 && S_ISREG(s.st_mode);
  }
};

std::FILE* stream(Opened& file) {
  std::FILE* out = ::fdopen(file.fd, "w");
  if (out != nullptr) (void)file.keep();  // 이제 fclose 가 닫는다
  return out;
}

// 새 파일. 있는 파일은 덮어쓰지 않는다 (관은 파일이 아니니 쓴다)
std::FILE* create(int folder, const std::string& name) {
  Opened file(folder, name, O_WRONLY | O_CREAT | O_EXCL);
  if (file.fd >= 0) return stream(file);
  if (errno != EEXIST) return nullptr;
  Opened other(folder, name, O_WRONLY);
  return other.fd < 0 || other.regular() ? nullptr : stream(other);
}

// 연 뒤에 지워진 파일: 쓰는 것은 끝까지 되지만 남는 것이 없다
bool erased(std::FILE* file) {
  struct stat s{};
  return ::fstat(::fileno(file), &s) != 0 || s.st_nlink == 0;
}

}  // namespace

Recording::Recording(Clock clock) : clock_(std::move(clock)), writer_([this] { write(); }) {}
Recording::Recording(const std::string& folder, Clock clock) : Recording(std::move(clock)) { start(folder); }

void Recording::start(const std::string& folder) {
  std::lock_guard<std::mutex> one(switch_);
  if (const Status now = status(); now.on) throw std::runtime_error("이미 적고 있다: " + now.folder);
  std::filesystem::create_directories(folder);  // 저장 장치가 느리면 여기서 기다린다. 제어가 쓰는 잠금 (mutex_) 은 아직 안 쥐었다
  Opened place(AT_FDCWD, folder, O_RDONLY | O_DIRECTORY);
  if (place.fd < 0) throw std::runtime_error("폴더를 열지 못했다 (링크는 따라가지 않는다): " + folder);
  struct stat s{};
  for (const char* file : {"state.csv", "command.csv", "arm_command.csv", "imu.csv", "scan.csv"})
    if (::fstatat(place.fd, file, &s, AT_SYMLINK_NOFOLLOW) == 0) throw std::runtime_error("이미 기록이 있다: " + folder);
  std::lock_guard<std::mutex> lock(mutex_);
  folder_fd_ = place.keep();
  folder_ = folder, error_.clear(), written_ = 0, started_ = clock_(), on_ = true;
}

std::string Recording::stop() {
  std::lock_guard<std::mutex> one(switch_);
  std::unique_lock<std::mutex> lock(mutex_);
  on_ = false;
  changed_.wait(lock, [&] { return waiting_ == 0 && !writing_; });
  std::deque<File> done;
  done.swap(files_);
  lock.unlock();  // 닫는 것도 저장 장치를 기다릴 수 있다
  std::string bad;
  for (File& f : done)
    if (f.out != nullptr) {
      const bool lost = erased(f.out);
      if (std::fclose(f.out) != 0 || lost) bad = f.name;
    }
  if (folder_fd_ >= 0) ::close(std::exchange(folder_fd_, -1));  // 쓰는 스레드는 새로 켜기 전까지 쉰다
  lock.lock();
  if (!bad.empty() && error_.empty()) error_ = "쓰지 못했다 (또는 지워졌다): " + folder_ + "/" + bad;
  return error_;
}

Recording::Status Recording::status() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return {on_, folder_, error_, on_ ? clock_() - started_ : 0.0, written_};
}

Recording::~Recording() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ending_ = true;
  }
  changed_.notify_all();
  writer_.join();
}

void Recording::row(const char* file, const char* header, const double* values, std::size_t count) {
  constexpr std::size_t kMost = 64u << 20;  // 저장 장치가 이만큼 (약 20분치) 밀리면 기록을 그만둔다: 로봇의 메모리를 다 쓰지 않게
  std::string line;
  char text[32];
  for (std::size_t i = 0; i < count; ++i) {
    std::snprintf(text, sizeof text, i == 0 ? "%.6f" : std::isfinite(values[i]) ? ",%.9g" : ",nan", values[i]);
    line += text;
  }
  line += '\n';
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!on_ || !error_.empty()) return;
    auto to = std::find_if(files_.begin(), files_.end(), [&](const File& f) { return f.name == file; });
    if (to == files_.end()) {
      files_.push_back({file, std::string(header) + "\n", nullptr});
      to = files_.end() - 1;
    }
    to->waiting += line;
    waiting_ += line.size(), written_ += line.size();
    if (waiting_ > kMost) error_ = "기록을 멈췄다 (제어는 계속한다). 저장 장치가 너무 느리다: " + folder_;
  }
  changed_.notify_all();
}

void Recording::write() {
  std::unique_lock<std::mutex> lock(mutex_);
  for (;;) {
    changed_.wait(lock, [&] { return waiting_ > 0 || ending_; });
    if (waiting_ == 0 || !error_.empty()) {
      if (ending_) break;
      for (File& f : files_) f.waiting = {};  // 멈춘 뒤에 남은 글은 버린다
      waiting_ = 0;
      changed_.notify_all();
      continue;
    }
    std::vector<std::pair<File*, std::string>> batch;
    for (File& f : files_)
      if (!f.waiting.empty()) batch.emplace_back(&f, std::exchange(f.waiting, {}));
    waiting_ = 0;
    writing_ = true;
    lock.unlock();
    std::string bad;
    for (auto& [f, text] : batch) {
      if (f->out == nullptr) f->out = create(folder_fd_, f->name);
      if (f->out == nullptr || std::fwrite(text.data(), 1, text.size(), f->out) != text.size() || std::fflush(f->out) != 0 || erased(f->out)) bad = folder_ + "/" + f->name;
    }
    lock.lock();
    writing_ = false;
    if (!bad.empty() && error_.empty()) {
      const std::string said = error_ = "기록을 멈췄다 (제어는 계속한다). 쓰지 못했다 (또는 지워졌다): " + bad;
      for (File& f : files_) f.waiting = {};
      waiting_ = 0;
      changed_.notify_all();
      lock.unlock();  // 화면에 쓰는 것도 막힐 수 있다 (안 읽는 파이프): 제어가 쓰는 잠금을 쥐고 하지 않는다
      std::fprintf(stderr, "%s\n", said.c_str());
      lock.lock();
      continue;
    }
    changed_.notify_all();
  }
  lock.unlock();
  for (File& f : files_)
    if (f.out != nullptr) std::fclose(f.out);
  if (folder_fd_ >= 0) ::close(folder_fd_);
}

std::string Recording::error() {
  std::unique_lock<std::mutex> lock(mutex_);
  changed_.wait(lock, [&] { return !error_.empty() || (waiting_ == 0 && !writing_); });
  return error_;
}

void RecordingOpenCr::write(const srf_engine::msgs::Twist& command) {
  const std::array row{files_.now(), command.linear.x, command.angular.z};
  inner_.write(command);
  files_.row("command.csv", "t,v,w", row.data(), row.size());
}

void RecordingOpenCr::write_arm(const std::array<double, 5>& position) {
  const std::array row{files_.now(), position[0], position[1], position[2], position[3], position[4]};
  inner_.write_arm(position);
  files_.row("arm_command.csv", "t,goal.joint1,goal.joint2,goal.joint3,goal.joint4,goal.gripper", row.data(), row.size());
}

void RecordingOpenCr::tick() {
  inner_.tick();
  const auto s = inner_.status();
  if (!s) return;
  const double t = files_.now() - inner_.status_age(), key = std::isfinite(s->uptime_ms) ? s->uptime_ms : t;
  if (key == seen_) return;  // 새로 온 상태만
  seen_ = key;
  const auto arm = inner_.arm_status();
  std::array<double, 9 + 15> row{t, s->uptime_ms, s->left_position, s->right_position, s->left_velocity, s->right_velocity, s->left_current, s->right_current, s->battery_voltage};
  for (std::size_t i = 0; i < 5; ++i) {
    row[9 + i] = arm.present ? arm.position[i] : NAN;
    row[14 + i] = arm.present ? arm.velocity[i] : NAN;
    row[19 + i] = arm.present ? arm.current[i] : NAN;
  }
  files_.row("state.csv",
             "t,uptime_ms,q.wheel_left_joint,q.wheel_right_joint,dq.wheel_left_joint,dq.wheel_right_joint,i.wheel_left_joint,i.wheel_right_joint,battery,"
             "q.joint1,q.joint2,q.joint3,q.joint4,q.gripper,dq.joint1,dq.joint2,dq.joint3,dq.joint4,dq.gripper,i.joint1,i.joint2,i.joint3,i.joint4,i.gripper",
             row.data(), row.size());
}

std::optional<srf_engine::msgs::Imu> RecordingOpenCr::consume_imu() {
  auto imu = inner_.consume_imu();
  if (imu) {
    const std::array row{files_.now(), imu->angular_velocity.x, imu->angular_velocity.y, imu->angular_velocity.z, imu->linear_acceleration.x, imu->linear_acceleration.y, imu->linear_acceleration.z, srf_engine::math::yaw_of(imu->orientation)};
    files_.row("imu.csv", "t,gx,gy,gz,ax,ay,az,yaw", row.data(), row.size());
  }
  return imu;
}

std::optional<srf_engine::msgs::LaserScan> RecordingLds::take_scan(double stamp) {
  auto scan = inner_.take_scan(stamp);
  if (scan) {
    std::vector<double> row{files_.now(), scan->angle_min, scan->angle_increment};
    row.insert(row.end(), scan->ranges.begin(), scan->ranges.end());
    files_.row("scan.csv", "t,angle_min,angle_step,ranges", row.data(), row.size());
  }
  return scan;
}

RecordingService::RecordingService(srf_engine::Context& context, Recording& files, std::string folder) {
  using srf_engine::Json;
  using srf_engine::msgs::String;
  service_ = context.services().create_service<String, String>(kRecordService, [&files, folder = std::move(folder)](const String& text) {
    namespace fs = std::filesystem;
    const auto parsed = Json::parse(text.data);
    if (!parsed) throw std::invalid_argument("JSON 이 아니다");
    const Json& request = *parsed;
    const auto plain = [](const std::string& name) {  // 폴더 하나 · 파일 하나의 이름만
      if (name.empty() || name.front() == '.' || name.find_first_of("/\\") != std::string::npos || name.find('\0') != std::string::npos) throw std::invalid_argument("이름이 아니다: " + name);
      return name;
    };
    const auto record = [&] {  // 폴더 안의 기록 하나
      const std::string name = plain(request["name"].as_string());
      auto place = std::make_unique<Opened>(AT_FDCWD, (fs::path(folder) / name).string(), O_RDONLY | O_DIRECTORY);
      if (place->fd < 0) throw std::invalid_argument("기록이 없다 (링크는 따라가지 않는다): " + name);
      return place;
    };
    const std::string op = request["op"].as_string();
    Json reply = Json::object();
    if (op == "files") {
      Json list = Json::array();
      const auto place = record();
      for (const auto& entry : fs::directory_iterator("/proc/self/fd/" + std::to_string(place->fd))) {
        const std::string name = entry.path().filename().string();
        struct stat s{};
        if (::fstatat(place->fd, name.c_str(), &s, AT_SYMLINK_NOFOLLOW) != 0 || !S_ISREG(s.st_mode)) continue;
        Json one = Json::object();
        one["name"] = name, one["size"] = static_cast<double>(s.st_size);
        list.push(std::move(one));
      }
      reply["files"] = std::move(list);
    } else if (op == "read") {
      const Opened in(record()->fd, plain(request["file"].as_string()), O_RDONLY | O_NONBLOCK);  // 관을 열다 기다리지 않는다
      std::string part(1u << 20, '\0');
      const auto offset = request["offset"].as_int();
      const ssize_t size = in.regular() && offset >= 0 ? ::pread(in.fd, part.data(), part.size(), offset) : -1;
      if (size < 0) throw std::invalid_argument("읽지 못했다: " + request["file"].as_string());
      part.resize(static_cast<std::size_t>(size));
      reply["next"] = offset + static_cast<std::int64_t>(part.size()), reply["text"] = std::move(part);
    } else {
      std::string error;
      if (op == "start") files.start((fs::path(folder) / plain(request["name"].as_string())).string());
      else if (op == "stop") error = files.stop();
      else if (op != "state") throw std::invalid_argument("모르는 일: " + op);
      const Recording::Status now = files.status();
      Json records = Json::array();
      std::error_code none;
      for (fs::directory_iterator it(folder, none), end; !none && it != end; it.increment(none))
        if (!it->is_symlink(none) && fs::exists(it->path() / "state.csv", none)) records.push(it->path().filename().string());
      reply["on"] = now.on, reply["name"] = fs::path(now.folder).filename().string(), reply["seconds"] = now.seconds, reply["bytes"] = static_cast<double>(now.bytes);
      reply["error"] = error.empty() ? now.error : error, reply["records"] = std::move(records);
    }
    return String{reply.dump()};
  });
}

}  // namespace physforge_srf
