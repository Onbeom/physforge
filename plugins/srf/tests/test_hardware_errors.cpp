// 지연 · 끊김 · 센서 오차 시험: 넣은 분포가 그대로 나오는가, 언제 생기는지가 씨앗마다 다른가, 도는 라이다가 맞게 휘는가
#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <numbers>
#include <thread>

#include <dlfcn.h>
#include <fcntl.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <srf_simulator/robots/robotis/turtlebot3_manipulation/turtlebot3_manipulation.hpp>
#include <srf_engine/context.hpp>
#include <srf_engine/math.hpp>
#include <srf_engine/msgs.hpp>
#include <srf_engine/util/json.hpp>

#include "physforge_srf/hardware_errors.hpp"
#include "physforge_srf/recorder.hpp"

using namespace physforge_srf;
static int failed = 0;
static void check(bool ok, const std::string& what) {
  std::printf("%s %s\n", ok ? "통과" : "실패", what.c_str());
  std::fflush(stdout);
  failed += ok ? 0 : 1;
}
static std::string n(double v, int digits = 3) {
  char text[32];
  std::snprintf(text, sizeof text, "%.*f", digits, v);
  return text;
}

static double now = 0.0;
static double clock_now() { return now; }

// 명령이 닿은 시각을 적는 가짜 보드. 바퀴는 1 rad/s 로 돈다
struct FakeBoard : opencr_srf::OpenCrDevice {
  std::vector<std::pair<double, double>> got;  // 닿은 시각, 값
  std::optional<srf_engine::msgs::Imu> imu;
  std::string name = "fake";
  void start() override {}
  void stop() override {}
  void connect() override {}
  void disconnect() override {}
  bool is_connected() const override { return true; }
  void write(const srf_engine::msgs::Twist& c) override { got.emplace_back(now, c.linear.x); }
  std::array<double, 5> arm{9, 9, 9, 9, 9};  // 관절마다 마지막에 닿은 명령
  void write_arm(const std::array<double, 5>& c) override {
    for (std::size_t i = 0; i < 5; ++i)
      if (std::isfinite(c[i])) arm[i] = c[i];
  }
  void set_arm_torque(bool) override {}
  void buzzer(int, int) override {}
  void reboot_arm(const std::array<bool, 5>&) override {}
  void tick() override {}
  std::optional<srf_engine::msgs::Imu> consume_imu() override { return std::exchange(imu, std::nullopt); }
  opencr_srf::ArmStatus arm_status() const override { return {}; }
  double left_position() const override { return now; }
  double right_position() const override { return -now; }
  double left_velocity() const override { return 1.0; }
  double right_velocity() const override { return -1.0; }
  std::optional<opencr_srf::BoardStatus> status() const override { return opencr_srf::BoardStatus{}; }
  double status_age() const override { return 0.0; }
  std::uint64_t error_count() const override { return 0; }
  std::uint64_t bad_lines() const override { return 0; }
  std::string last_error() const override { return {}; }
  const std::string& port() const override { return name; }
};

static HardwareErrors from(const std::string& text) { return read_errors(*srf_engine::Json::parse(text)); }
static bool rejects(const std::string& text) {
  try { (void)from(text); } catch (const std::invalid_argument&) { return true; }
  return false;
}
static srf_engine::msgs::Twist twist(double v) {
  srf_engine::msgs::Twist t;
  t.linear.x = v;
  return t;
}

// 50 Hz 로 번호를 매긴 명령을 seconds 동안 보내고, 번호마다 늦은 시간을 잰다
static std::vector<double> delays(const HardwareErrors& e, double seconds, std::uint64_t* stalls = nullptr, bool* ordered = nullptr) {
  now = 0.0;
  FakeBoard board;
  LateOpenCr late(board, e, clock_now);
  long sent = 0;
  for (long k = 0; k < static_cast<long>(seconds * 500); ++k) {
    now = static_cast<double>(k) * 0.002;
    if (k % 10 == 0) late.write(twist(static_cast<double>(sent++)));
    late.step();
  }
  std::vector<double> out;
  double last = -1.0;
  for (const auto& [t, v] : board.got) {
    if (ordered != nullptr) *ordered = *ordered && v > last;
    last = v;
    out.push_back(t - v * 0.02);
  }
  if (stalls != nullptr) *stalls = late.stalls();
  return out;
}
static double quantile(std::vector<double> v, double q) {
  std::sort(v.begin(), v.end());
  return v[static_cast<std::size_t>(q * static_cast<double>(v.size() - 1))];
}

static std::atomic<int> slow_storage_ms{0};  // 폴더를 만드는 데 걸리는 시간: 느린 저장 장치를 흉내 낸다
extern "C" int mkdir(const char* path, mode_t mode) noexcept {
  std::this_thread::sleep_for(std::chrono::milliseconds(slow_storage_ms.load()));
  return static_cast<int>(::syscall(SYS_mkdirat, AT_FDCWD, path, mode));
}

static std::atomic<bool> no_stream{false};  // 파일은 열렸는데 메모리가 모자라 쓸 준비를 못 한다
extern "C" FILE* fdopen(int fd, const char* how) noexcept {
  if (no_stream) return errno = ENOMEM, nullptr;
  static const auto real = reinterpret_cast<FILE* (*)(int, const char*)>(::dlsym(RTLD_NEXT, "fdopen"));
  return real(fd, how);
}
static long open_files() {
  namespace fs = std::filesystem;
  return std::distance(fs::directory_iterator("/proc/self/fd"), fs::directory_iterator());
}

static void recording_fails_softly() {
  namespace fs = std::filesystem;
  const fs::path folder = fs::temp_directory_path() / ("physforge_rec_" + std::to_string(::getpid()));
  const double row[2] = {1.0, 2.0};
  const auto fails = [&](auto prepare) {
    Recording files(folder.string(), [] { return 0.0; });
    prepare();
    bool threw = false;
    try {
      for (int i = 0; i < 3000; ++i) files.row("scan.csv", "t,x", row, 2);
    } catch (...) {
      threw = true;
    }
    const bool told = !files.error().empty();
    fs::remove_all(folder);
    return !threw && told;
  };
  double slowest = 0.0;  // 아무도 읽지 않는 관 = 끝없이 멈칫하는 저장 장치
  {
    Recording files(folder.string(), [] { return 0.0; });
    if (::mkfifo((folder / "scan.csv").c_str(), 0600) != 0) check(false, "mkfifo");
    for (int i = 0; i < 20000; ++i) {
      const auto t = std::chrono::steady_clock::now();
      files.row("scan.csv", "t,x", row, 2);
      slowest = std::max(slowest, std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count());
    }
    std::thread([&] { std::ifstream in(folder / "scan.csv"); std::string line; while (std::getline(in, line)) {} }).detach();
    check(files.error().empty(), "저장 장치가 다시 돌면 밀린 것을 다 쓴다");
  }
  fs::remove_all(folder);
  check(slowest < 0.05, "저장 장치가 멈춰도 제어는 기다리지 않는다 (가장 긴 한 줄 " + n(slowest * 1e3, 2) + " ms)");
  double held = 0.0;
  {  // 오류를 알리는 글도 막힐 수 있다: 아무도 안 읽어 꽉 찬 표준 오류
    int pipe[2];
    if (::pipe(pipe) != 0) return check(false, "pipe");
    ::fcntl(pipe[1], F_SETFL, O_NONBLOCK);
    const std::array<char, 4096> filler{};
    while (::write(pipe[1], filler.data(), filler.size()) > 0) {}
    ::fcntl(pipe[1], F_SETFL, 0);
    std::fflush(stderr);
    const int before = ::dup(STDERR_FILENO);
    ::dup2(pipe[1], STDERR_FILENO);
    auto files = std::make_unique<Recording>(folder.string(), [] { return 0.0; });
    fs::create_directory(folder / "scan.csv");
    files->row("scan.csv", "t,x", row, 2);
    std::thread reader([&] {
      std::this_thread::sleep_for(std::chrono::milliseconds(400));
      std::array<char, 1 << 17> all;
      (void)!::read(pipe[0], all.data(), all.size());
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    const auto t = std::chrono::steady_clock::now();
    for (int i = 0; i < 100; ++i) files->row("scan.csv", "t,x", row, 2);
    const bool told = !files->stop().empty();
    held = std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count();
    reader.join();
    files.reset();  // 쓰는 스레드가 관을 다 쓴 뒤에 닫는다
    ::dup2(before, STDERR_FILENO);
    for (const int one : {before, pipe[0], pipe[1]}) ::close(one);
    check(told && held < 0.1, "표준 오류가 막혀도 제어는 기다리지 않는다 (" + n(held * 1e3, 2) + " ms)");
  }
  fs::remove_all(folder);
  for (const char* name : {"imu.csv", "scan.csv"}) {  // 일부만 있는 기록도 기록이다
    fs::create_directories(folder);
    std::ofstream(folder / name) << "먼저 있던 것\n";
    bool refused = false;
    try {
      Recording again(folder.string(), [] { return 0.0; });
    } catch (const std::runtime_error&) {
      refused = true;
    }
    check(refused, std::string(name) + " 만 있어도 새로 적지 않는다");
    fs::remove_all(folder);
  }
  std::string kept;
  const bool late = fails([&] { std::ofstream(folder / "scan.csv") << "남의 것"; });
  {
    Recording files(folder.string(), [] { return 0.0; });
    std::ofstream(folder / "scan.csv") << "남의 것";
    files.row("scan.csv", "t,x", row, 2);
    (void)files.error();
    std::getline(std::ifstream(folder / "scan.csv"), kept);
  }
  fs::remove_all(folder);
  check(late && kept == "남의 것", "켠 뒤에 생긴 파일도 덮어쓰지 않는다");
  check(fails([&] { fs::remove_all(folder); }) && fails([&] { fs::create_symlink("/dev/full", folder / "scan.csv"); }), "폴더가 없어지거나 파일 자리에 링크가 있어도 예외 없이 기록만 멈추고 까닭을 알려 준다");
  for (const bool more : {true, false}) {  // 적던 파일이 지워진다: 쓰기는 계속 되지만 남는 것이 없다
    Recording files(folder.string(), [] { return 0.0; });
    files.row("scan.csv", "t,x", row, 2);
    const bool fine = files.error().empty();
    fs::remove_all(folder);
    if (more) files.row("scan.csv", "t,x", row, 2);
    const bool at_once = !more || !files.error().empty();  // 더 적었으면 끌 때까지 기다리지 않고 바로 안다
    check(fine && at_once && !files.stop().empty(), std::string("적던 기록이 지워지면 알린다 (지워진 뒤에 ") + (more ? "더 적음)" : "안 적음)"));
  }
  const long before_leak = open_files();
  no_stream = true;
  const bool told = fails([] {}) && fails([] {}) && fails([] {});
  no_stream = false;
  check(told && open_files() == before_leak, "파일을 열다 만 것이 새지 않는다 (" + std::to_string(open_files() - before_leak) + "개)");
  rlimit usual{}, small{};
  ::getrlimit(RLIMIT_FSIZE, &usual);
  small = usual, small.rlim_cur = 4096;
  const auto before = std::signal(SIGXFSZ, SIG_IGN);
  const bool full = fails([&] { ::setrlimit(RLIMIT_FSIZE, &small); });  // 파일이 더 커지지 못한다 = 꽉 찬 저장 장치
  ::setrlimit(RLIMIT_FSIZE, &usual);
  std::signal(SIGXFSZ, before);
  check(full, "저장 장치가 꽉 차도 예외 없이 기록만 멈추고 까닭을 알려 준다");
}

// 화면의 녹화 단추: 켜고 끄고 · 조금씩 가져가기
static void recording_by_service() {
  namespace fs = std::filesystem;
  using srf_engine::Json;
  using srf_engine::msgs::String;
  const fs::path folder = fs::temp_directory_path() / ("physforge_switch_" + std::to_string(::getpid()));
  double now = 10.0;
  Recording files([&] { return now; });
  srf_engine::Context context;
  RecordingService service(context, files, folder.string());
  const auto ask = [&](const std::string& text) { return Json::parse(context.services().call<String, String>(kRecordService, String{text}).data).value(); };
  const auto refused = [&](const std::string& text) {
    try {
      ask(text);
    } catch (const std::exception&) {
      return true;
    }
    return false;
  };
  const double row[2] = {1.0, 2.0};
  files.row("state.csv", "t,x", row, 2);
  check(!ask(R"({"op": "state"})")["on"].as_bool() && !fs::exists(folder), "켜기 전에는 적지 않는다");
  ask(R"({"op": "start", "name": "첫째"})");
  now = 12.5;
  for (int i = 0; i < 300000; ++i) files.row("state.csv", "t,x", row, 2);
  const Json during = ask(R"({"op": "state"})");
  check(during["on"].as_bool() && during["name"].as_string() == "첫째" && during["seconds"].as_double() == 2.5 && during["bytes"].as_double() == 300000.0 * 11, "녹화 중인 이름 · 시간 · 양을 알려 준다");
  check(refused(R"({"op": "start", "name": "둘째"})"), "녹화 중에 또 켜면 거절");
  const Json after = ask(R"({"op": "stop"})");
  files.row("state.csv", "t,x", row, 2);
  check(!after["on"].as_bool() && after["error"].as_string().empty() && after["records"].as_array().size() == 1 && files.error().empty(), "끄면 남은 것을 다 쓴다");
  std::string all;
  for (std::int64_t size = ask(R"({"op": "files", "name": "첫째"})")["files"].as_array().at(0)["size"].as_int(), at = 0; at < size;) {
    const Json part = ask(R"({"op": "read", "name": "첫째", "file": "state.csv", "offset": )" + std::to_string(at) + "}");
    all += part["text"].as_string(), at = part["next"].as_int();
  }
  std::ifstream in(folder / "첫째/state.csv", std::ios::binary);
  check(all.size() == 4 + 300000u * 11 && all == std::string(std::istreambuf_iterator<char>(in), {}), "조금씩 가져간 것을 이으면 그대로다");
  check(refused(R"({"op": "start", "name": "첫째"})") && refused(R"({"op": "start", "name": "../밖"})") && refused(R"({"op": "read", "name": "첫째", "file": "../../x", "offset": 0})"), "있는 이름 · 폴더 밖을 가리키는 이름은 거절");
  ask(R"({"op": "start", "name": "둘째"})");
  files.row("state.csv", "t,x", row, 2);
  check(ask(R"({"op": "stop"})")["records"].as_array().size() == 2 && fs::file_size(folder / "둘째/state.csv") == 15, "이어서 새 기록을 적는다");
  // 폴더 밖을 가리키는 링크: 로봇의 /dev/shm 은 다른 사람도 쓸 수 있다
  const fs::path outside = folder.string() + "_밖";
  fs::create_directories(outside);
  std::ofstream(outside / "비밀") << "밖의 것";
  fs::create_directory_symlink(outside, folder / "링크");
  fs::create_symlink(outside / "비밀", folder / "첫째/링크.csv");
  check(refused(R"({"op": "start", "name": "링크"})") && refused(R"({"op": "files", "name": "링크"})") && refused(R"({"op": "read", "name": "링크", "file": "비밀", "offset": 0})") &&
            refused(R"({"op": "read", "name": "첫째", "file": "링크.csv", "offset": 0})") && ask(R"({"op": "files", "name": "첫째"})")["files"].as_array().size() == 1 && !fs::exists(outside / "state.csv"),
        "링크를 따라 폴더 밖을 읽거나 쓰지 않는다");
  if (::mkfifo((folder / "첫째/관").c_str(), 0600) != 0) check(false, "mkfifo");
  check(refused(R"({"op": "read", "name": "첫째", "file": "관", "offset": 0})"), "관을 읽으라고 해도 기다리지 않고 거절");
  // 적는 동안 폴더 자리가 바깥을 가리키는 링크로 바뀐다
  ask(R"({"op": "start", "name": "바뀜"})");
  files.row("state.csv", "t,x", row, 2);
  (void)files.error();
  fs::rename(folder / "바뀜", folder / "옮긴 것");
  fs::create_directory_symlink(outside, folder / "바뀜");
  files.row("imu.csv", "t,x", row, 2);
  check(ask(R"({"op": "stop"})")["error"].as_string().empty() && fs::exists(folder / "옮긴 것/imu.csv") && !fs::exists(outside / "imu.csv"), "적는 동안 폴더 자리가 링크로 바뀌어도 처음 연 폴더에만 적는다");
  // 읽는 동안 폴더와 링크가 쉴 새 없이 바뀐다: 보는 것과 여는 것 사이의 틈
  std::ofstream(folder / "첫째/비밀") << "안의 것";
  std::atomic<bool> done{false};
  std::thread swapping([&] {
    std::error_code none;
    while (!done) {
      fs::rename(folder / "첫째", folder / "잠깐", none), fs::create_directory_symlink(outside, folder / "첫째", none);
      std::this_thread::yield();
      fs::remove(folder / "첫째", none), fs::rename(folder / "잠깐", folder / "첫째", none);
    }
  });
  int in_reach = 0, leaked = 0;
  for (int i = 0; i < 5000; ++i) try {
      const std::string text = ask(R"({"op": "read", "name": "첫째", "file": "비밀", "offset": 0})")["text"].as_string();
      in_reach += text == "안의 것", leaked += text == "밖의 것";
    } catch (const std::exception&) {
    }
  done = true;
  swapping.join();
  check(leaked == 0 && in_reach > 0, "폴더가 링크와 뒤바뀌는 틈에도 밖의 것을 읽지 않는다 (안의 것 " + std::to_string(in_reach) + "번, 밖의 것 " + std::to_string(leaked) + "번)");
  fs::remove_all(outside);

  // 켜고 끄는 동안 저장 장치가 멈칫해도 제어는 기다리지 않는다: 아무도 읽지 않는 관에 적다가 끄면 끄는 쪽만 기다린다
  Recording slow([&] { return now; });
  slow.start((folder / "셋째").string());
  if (::mkfifo((folder / "셋째/scan.csv").c_str(), 0600) != 0) check(false, "mkfifo");
  slow.row("scan.csv", "t,x", row, 2);
  std::thread stopping([&] { (void)slow.stop(); });
  std::thread starting([&] {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    slow.start((folder / "넷째").string());
  });
  double longest = 0.0;
  for (int i = 0; i < 100; ++i) {
    const auto t = std::chrono::steady_clock::now();
    slow.row("state.csv", "t,x", row, 2);
    (void)slow.status();
    longest = std::max(longest, std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count());
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  const bool waited = !slow.status().on;
  std::thread([path = folder / "셋째/scan.csv"] { std::ifstream in(path); std::string line; while (std::getline(in, line)) {} }).join();
  stopping.join(), starting.join();
  double starting_s = 0.0, during_start = 0.0;
  {  // 켜면서 폴더를 만드는 데 0.3초
    Recording fresh([&] { return now; });
    slow_storage_ms = 300;
    std::atomic<bool> begun{false};
    std::thread start([&] {
      const auto t = std::chrono::steady_clock::now();
      fresh.start((folder / "다섯째").string());
      starting_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count(), begun = true;
    });
    while (!begun) {
      const auto t = std::chrono::steady_clock::now();
      fresh.row("state.csv", "t,x", row, 2);
      (void)fresh.status();
      during_start = std::max(during_start, std::chrono::duration<double>(std::chrono::steady_clock::now() - t).count());
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    start.join();
    slow_storage_ms = 0;
  }
  check(starting_s >= 0.3 && during_start < 0.05, "켜는 데 " + n(starting_s, 2) + "초 걸려도 제어는 기다리지 않는다 (" + n(during_start * 1e3, 2) + " ms)");
  check(longest < 0.05 && waited && slow.status().on && fs::path(slow.status().folder).filename() == "넷째", "끄고 켜는 것이 저장 장치를 기다려도 제어는 기다리지 않는다 (" + n(longest * 1e3, 2) + " ms)");
  (void)slow.stop();
  fs::remove_all(folder);
}

int main() {
  mju_user_warning = [](const char*) {};
  const std::string head = R"({"format":"physforge_srf.hardware_errors","seed":)";
  const std::string real = R"(,"board":{"command_delay":[0.043,0.060,0.073,0.079,0.085,0.090,0.095,0.115,0.148]}})";

  // 1) 지연
  bool ordered = true;
  const auto d = delays(from(head + "1" + real), 1200.0, nullptr, &ordered);
  std::printf("   지연 5·50·95%%: %.3f %.3f %.3f (넣은 것 0.052 0.085 0.135)\n", quantile(d, .05), quantile(d, .5), quantile(d, .95));
  check(std::abs(quantile(d, .05) - .0515) < .004 && std::abs(quantile(d, .5) - .085) < .003 && std::abs(quantile(d, .95) - .1348) < .006, "지연이 넣은 분포대로 흔들린다");
  check(ordered, "명령의 차례는 바뀌지 않는다");
  double same = 0.0, apart = 0.0, var = 0.0, mean = 0.0;
  for (double x : d) mean += x / static_cast<double>(d.size());
  const std::size_t far = 100;  // 2초쯤
  for (std::size_t i = 0; i + far < d.size(); ++i) var += (d[i] - mean) * (d[i] - mean), same += (d[i] - mean) * (d[i + 1] - mean), apart += (d[i] - mean) * (d[i + far] - mean);
  check(same / var > .7 && std::abs(apart / var) < .15, "바로 다음 것은 비슷하고 (상관 " + n(same / var, 2) + ") 2초 뒤는 못 맞힌다 (상관 " + n(apart / var, 2) + ")");
  check(delays(from(head + "1" + real), 20.0) == delays(from(head + "1" + real), 20.0) && delays(from(head + "1" + real), 20.0) != delays(from(head + "2" + real), 20.0), "씨앗이 같으면 같고, 다르면 다르다");
  const auto none = delays(from(head + "1}"), 5.0);
  check(quantile(none, 1.0) < 1e-9, "아무것도 안 적으면 늦지 않는다");

  // 2) 끊김: 때를 못 맞히고, 끊긴 동안은 명령도 상태도 멈춘다
  const std::string cut = R"(,"board":{"stalls_per_minute":2,"stall_length":[0.31,0.35,0.45,1.5],"feedback_period":0.02}})";
  std::uint64_t count = 0, other = 0;
  const auto s = delays(from(head + "1" + cut), 3600.0, &count);
  (void)delays(from(head + "2" + cut), 3600.0, &other);
  check(count > 85 && count < 155 && other != count, "한 시간에 끊김 " + std::to_string(count) + "번 · 다른 씨앗 " + std::to_string(other) + "번 (넣은 것 분에 2번)");
  std::uint64_t often = 0;  // 분에 12번 · 한 번에 5초: 끊기지 않고 돈 1분에 12번 (변환기가 재는 것과 같은 뜻)
  (void)delays(from(head + R"(1,"board":{"stalls_per_minute":12,"stall_length":5}})"), 6000.0, &often);
  const double running = (6000.0 - 5.0 * static_cast<double>(often)) / 60.0, per = static_cast<double>(often) / running;
  check(std::abs(per - 12.0) < 1.5, "긴 끊김: 돈 시간 1분에 " + n(per, 2) + "번 (넣은 것 12번)");
  now = 0.0;
  FakeBoard board;
  LateOpenCr late(board, from(head + "1" + cut), clock_now);
  double worst_age = 0.0, worst_gap = 0.0, last = 0.0;
  for (long k = 0; k < 150000; ++k) {
    now = static_cast<double>(k) * 0.002;
    if (k % 10 == 0) late.write(twist(1.0));
    late.step();
    if (k > 20) worst_age = std::max(worst_age, late.status_age());
    if (!board.got.empty() && board.got.back().first != last) worst_gap = std::max(worst_gap, board.got.back().first - last), last = board.got.back().first;
  }
  check(worst_age > .3 && worst_age < 1.6 && worst_gap > .3 && worst_gap < 1.6, "끊긴 동안 상태가 낡고 (최대 " + n(worst_age, 2) + "초) 명령도 안 닿는다 (최대 " + n(worst_gap, 2) + "초)");
  int stopped = 0, seeds = 0;
  for (int seed = 1; seed <= 40; ++seed, ++seeds) {  // 분에 0 ~ 6번: 켠 날마다 빈도가 다르다
    std::uint64_t c = 0;
    (void)delays(from(head + std::to_string(seed) + R"(,"board":{"stalls_per_minute":[0,0,0,6],"stall_length":0.4}})"), 60.0, &c);
    stopped += c > 0;
  }
  check(stopped > 2 && stopped < 25, "켤 때마다 끊김 빈도가 다르다: 40번 가운데 " + std::to_string(stopped) + "번만 끊긴다");

  // 3) 명령이 안 오면 보드가 세운다
  now = 0.0;
  FakeBoard safe;
  LateOpenCr guard(safe, from(head + R"(1,"board":{"command_timeout":0.5}})"), clock_now);
  guard.write(twist(0.3));
  for (int k = 0; k <= 500; ++k) now = k * 0.002, guard.step();
  check(safe.got.size() == 2 && safe.got[1].second == 0.0 && std::abs(safe.got[1].first - .502) < .003, "명령이 0.5초 끊기면 바퀴를 세운다");

  now = 0.0;  // 팔: 관절마다 따로 온 명령 (빈 칸 = 그 관절은 그대로) 이 한꺼번에 닿아도 하나도 안 잃는다
  FakeBoard joints;
  LateOpenCr arm_line(joints, from(head + R"(1,"board":{"command_delay":0.1}})"), clock_now);
  constexpr double kHold = std::numeric_limits<double>::quiet_NaN();
  arm_line.write_arm({.1, kHold, kHold, kHold, kHold});
  arm_line.write_arm({kHold, .2, kHold, kHold, kHold});
  arm_line.write_arm({.3, kHold, kHold, kHold, .01});
  now = 0.2;
  arm_line.step();
  check(joints.arm == std::array<double, 5>{.3, .2, 9, 9, .01}, "한꺼번에 닿은 팔 명령은 관절마다 마지막 것이 남는다");

  // 4) 보드의 센서: 엔코더 칸 · 자이로 · 바퀴 전류
  now = 0.0;
  FakeBoard sensors;
  LateOpenCr noisy(sensors, from(head + R"(5,"board":{"gyro_bias":0.01,"gyro_sigma":0.002,"gyro_scale":1.02,"current_idle":0.05,"feedback_delay":0.03}})"), clock_now, [] { return std::array{0.3, -0.3}; });
  double sum = 0.0, square = 0.0, tick = 0.0, yaw = 0.0;
  int got = 0;
  for (int k = 1; k <= 20000; ++k) {
    now = k * 0.002;
    if (k % 5 == 0) {
      sensors.imu.emplace();
      sensors.imu->header.stamp = now;
      sensors.imu->angular_velocity.z = 0.5;
      sensors.imu->orientation = srf_engine::math::from_yaw(0.5 * now);
    }
    noisy.step();
    if (const auto imu = noisy.consume_imu()) sum += imu->angular_velocity.z, square += imu->angular_velocity.z * imu->angular_velocity.z, ++got, yaw = srf_engine::math::yaw_of(imu->orientation) - 0.5 * imu->header.stamp;
    tick = std::max(tick, std::abs(std::remainder(noisy.left_position(), 2.0 * std::numbers::pi / 4096.0)));
  }
  const double average = sum / got, spread = std::sqrt(square / got - average * average);
  check(std::abs(average - .52) < 1e-3 && std::abs(spread - .002) < 3e-4, "자이로: 치우침 · 배율 · 흩어짐 (평균 " + n(average, 4) + ", 흩어짐 " + n(spread, 4) + ")");
  check(std::abs(std::remainder(yaw - .02 * 40.0, 2.0 * std::numbers::pi)) < .02, "자이로 오차는 방향에 쌓인다 (40초에 " + n(std::remainder(yaw, 2.0 * std::numbers::pi), 2) + " rad)");
  check(tick < 1e-9 && std::abs(noisy.left_position() - (now - .03)) < .022, "엔코더는 칸으로, 늦게 온다");
  const auto status = noisy.status();
  check(status && std::abs(status->left_current - (.3 * 2.3 / 3.0 + .05)) < 1e-9 && std::abs(status->right_current + (.3 * 2.3 / 3.0 + .05)) < 1e-9, "바퀴 전류는 모터 힘에서 나온다 (방향 포함)");

  // 5) 도는 라이다
  srf_simulator::World world;
  world.enable_physics();
  for (const auto& [x, y, hx, hy] : {std::array{2.0, 0.0, 0.05, 2.0}, std::array{-2.0, 0.0, 0.05, 2.0}, std::array{0.0, 2.0, 2.0, 0.05}, std::array{0.0, -2.0, 2.0, 0.05}}) {
    srf_simulator::Wall wall;
    wall.center_x = x, wall.center_y = y, wall.half_x = hx, wall.half_y = hy;
    world.add_wall(wall);
  }
  using Robot = srf_simulator::robots::robotis::TurtleBot3Manipulation;
  auto* robot = static_cast<Robot*>(world.add(std::make_unique<Robot>(), srf_engine::msgs::Pose2D{0.2, -0.1, 0.3}));
  const auto run = [&](SweepingLds& lidar, double turn, double seconds) {  // 도는 동안의 스캔들과 다 잰 때의 몸 방향
    std::vector<std::pair<srf_engine::msgs::LaserScan, double>> scans;
    for (int k = 0; k < static_cast<int>(seconds * 500); ++k) {
      srf_engine::msgs::Twist command;
      command.angular.z = turn;
      robot->set_command(command);
      world.step(0.002);
      now = world.time();
      lidar.step(world);
      if (auto scan = lidar.take_scan(now)) scans.emplace_back(std::move(*scan), robot->pose.theta);
    }
    return scans;
  };
  const auto truth = [&](double beam, double yaw_now) {  // 네모 방 안에서 그 방향의 벽까지
    const double a = yaw_now + beam * std::numbers::pi / 180.0, x = robot->pose.x - 0.024 * std::cos(yaw_now), y = robot->pose.y - 0.024 * std::sin(yaw_now);
    return std::min((std::cos(a) > 0 ? 1.95 - x : -1.95 - x) / std::cos(a), (std::sin(a) > 0 ? 1.95 - y : -1.95 - y) / std::sin(a));
  };
  now = world.time();
  SweepingLds clean(from(head + "1}"), "base_scan", clock_now);
  auto scans = run(clean, 0.0, 1.05);
  double worst = 0.0;
  for (int b = 0; b < 360; ++b) worst = std::max(worst, std::abs(scans.back().first.ranges[static_cast<std::size_t>(b)] - truth(b, robot->pose.theta)));
  check(scans.size() == 10 && worst < .01, "멈춰 있으면 참 거리와 같다 (10 Hz, 가장 큰 차이 " + n(worst * 1e3, 1) + " mm)");
  (void)run(clean, 1.0, 1.0);
  scans = run(clean, 1.0, 0.5);
  const auto fit = [&](const srf_engine::msgs::LaserScan& scan, double end, double turn) {  // beam 0 부터 시계 방향으로 재서 beam 1 에서 끝난다
    double total = 0.0;
    for (int k = 0; k < 360; ++k) {
      const int beam = (360 - k) % 360;
      const double e = scan.ranges[static_cast<std::size_t>(beam)] - truth(beam, end - turn * 0.1 * (1.0 - k / 360.0));
      total += std::min(e * e, 0.01);
    }
    return std::sqrt(total / 360.0);
  };
  const double speed = (scans[3].second - scans[1].second) / 0.2, right = fit(scans[3].first, scans[3].second, speed), frozen = fit(scans[3].first, scans[3].second, 0.0), reverse = fit(scans[3].first, scans[3].second, 2.0 * speed);
  check(right < .01 && frozen > 3.0 * right && reverse > 3.0 * right, "돌면서 재면 그만큼 휜다 (차례로 잰 셈 " + n(right * 1e3, 1) + " mm, 한순간에 잰 셈 " + n(frozen * 1e3, 1) + " mm)");
  (void)run(clean, 0.0, 1.0);
  now = world.time();
  SweepingLds dirty(from(head + R"(3,"lidar":{"range_sigma":[[0.5,0.001],[2.0,0.004]],"dropout":0.02,"delay":[0.01,0.05],"blocked":[[170,190]],"range_scale":1.01}})"), "base_scan", clock_now);
  scans = run(dirty, 0.0, 20.0);
  double bias = 0.0, noise = 0.0;
  long hits = 0, empty = 0;
  for (const auto& [scan, end] : scans)
    for (int b = 0; b < 360; ++b) {
      if (b >= 170 && b <= 190) continue;
      const double r = scan.ranges[static_cast<std::size_t>(b)], t = truth(b, robot->pose.theta);
      if (!std::isfinite(r)) ++empty;
      else if (std::abs(t - 2.0) < .2) bias += r / t - 1.0, noise += (r - 1.01 * t) * (r - 1.01 * t), ++hits;
    }
  const double lost = static_cast<double>(empty) / static_cast<double>(scans.size() * 339);
  check(std::abs(bias / static_cast<double>(hits) - .01) < 5e-4 && std::abs(std::sqrt(noise / static_cast<double>(hits)) - .004) < 6e-4 && std::abs(lost - .02) < .003 && !std::isfinite(scans[5].first.ranges[180]),
        "라이다: 눈금 +1 % · 흩어짐 " + n(std::sqrt(noise / static_cast<double>(hits)) * 1e3, 1) + " mm · 빈 칸 " + n(lost * 100, 1) + " % · 가린 각");

  // 6) 파일
  check(rejects(R"({"format":"다른것"})") && rejects(head + R"(1,"lidar":{"dropout":2}})") && rejects(head + R"(1,"lidar":{"range_sigma":[[1,-0.1]]}})") && rejects(head + R"(1,"board":{"comand_delay":0.1}})") && rejects(head + R"(1,"board":{"command_delay":[0.2,0.1]}})") && rejects(head + R"(1,"board":{"command_delay":-0.1}})") &&
            rejects(head + R"(1,"lidar":{"dropout":"많이"}})"), "틀린 이름 · 못 쓰는 값은 오류");
  (void)s;
  recording_fails_softly();
  recording_by_service();
  std::printf("%s\n", failed ? "실패 있음" : "모두 통과");
  return failed ? 1 : 0;
}
