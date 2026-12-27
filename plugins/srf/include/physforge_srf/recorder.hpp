#pragma once

// 로봇에서 오간 것을 한 시계로 적는다 (실물 보드 · 시뮬 보드 똑같이). 하드웨어 인터페이스를 감싸므로 SRF 쪽 코드는 고치지 않는다.
// 앱의 diagnostics 는 바퀴 전류를 1초에 한 번만 내보내 마찰을 풀 수 없다 → 보드가 보내는 대로 (약 50 Hz) 모두 적는다.
//
//   physforge_srf::Recording files("/dev/shm/기록 폴더", clock);   // 로봇에서는 메모리 폴더에 적고 끝난 뒤 옮긴다 (4분에 약 13 MB)
//   physforge_srf::RecordingOpenCr board(serial, files);
//   physforge_srf::RecordingLds lidar(lds03, files);
//   Engine engine(context, &board, &lidar, ...);
// 화면에서 켜고 끄려면 (Sim2Real 탭) 폴더 없이 만들고 서비스를 단다:
//   physforge_srf::Recording files(clock);
//   physforge_srf::RecordingService service(context, files, "/dev/shm/physforge");
// 제어 주기는 적을 글을 메모리에 넘기기만 하고, 파일에는 따로 도는 스레드가 쓴다 → 저장 장치가 멈칫하거나 꽉 차도 제어는 멈추지 않는다.
// 그래도 로봇에서는 메모리 폴더를 권한다: SD 카드가 멈칫하면 (옛 구성에서 4.27초) 카드를 쓰는 다른 프로그램이 느려진다
//
// 그다음 python3 convert/recording.py <기록 폴더> -o <결과 폴더> 가 PhysForge 측정 파일로 바꾼다.

#include <array>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

#include <srf_engine/service.hpp>

#include "physforge_srf/hardware_errors.hpp"

namespace srf_engine {
class Context;
}

namespace physforge_srf {

class Recording {
 public:
  explicit Recording(Clock clock);                    // 아직 적지 않는다: start() 부터
  Recording(const std::string& folder, Clock clock);  // 바로 적는다
  ~Recording();                                       // 남은 것을 다 쓰고 닫는다
  Recording(const Recording&) = delete;
  Recording& operator=(const Recording&) = delete;
  void start(const std::string& folder);  // 폴더를 만든다. 이미 기록이 있거나 (덮어쓰지 않는다) 적는 중이거나 폴더 자리에 링크가 있으면 std::runtime_error
  std::string stop();                     // 남은 것을 다 쓰고 닫는다. 도중에 멈췄으면 그 까닭
  struct Status {
    bool on = false;
    std::string folder, error;
    double seconds = 0.0;
    std::size_t bytes = 0;  // 지금까지 적은 양
  };
  [[nodiscard]] Status status() const;
  [[nodiscard]] double now() const { return clock_(); }
  void row(const char* file, const char* header, const double* values, std::size_t count);  // 기다리지도 예외를 내지도 않는다. 못 쓰게 되면 기록만 멈춘다: 로봇은 계속 움직인다
  [[nodiscard]] std::string error();  // 넘긴 것을 다 쓸 때까지 기다린 뒤, 기록이 멈췄으면 그 까닭을 준다 (잘 적고 있으면 빈 글). 제어 주기 안에서는 부르지 않는다

 private:
  struct File {
    std::string name, waiting;  // 아직 안 쓴 글
    std::FILE* out = nullptr;   // 쓰는 스레드만 만진다
  };
  void write();      // 쓰는 스레드
  int folder_fd_ = -1;  // 켤 때 연 폴더. 적는 동안 그 자리가 다른 폴더나 링크로 바뀌어도 처음 연 곳에만 적는다
  std::string folder_, error_;
  Clock clock_;
  bool on_ = false;
  double started_ = 0.0;
  std::size_t written_ = 0;
  std::mutex switch_;          // 켜고 끄기는 하나씩. 저장 장치를 기다릴 수 있으므로 제어 주기에서는 켜고 끄지 않는다
  mutable std::mutex mutex_;   // 제어 주기도 잡는다: 쥔 채로 파일을 만지지 않는다
  std::condition_variable changed_;
  std::deque<File> files_;  // 더해도 있던 것의 자리가 바뀌지 않는다
  std::size_t waiting_ = 0;
  bool writing_ = false, ending_ = false;
  std::thread writer_;
};

class RecordingOpenCr final : public OpenCrWrapper {
 public:
  RecordingOpenCr(opencr_srf::OpenCrDevice& inner, Recording& files) : OpenCrWrapper(inner), files_(files) {}
  void write(const srf_engine::msgs::Twist& command) override;
  void write_arm(const std::array<double, 5>& position) override;
  void tick() override;
  [[nodiscard]] std::optional<srf_engine::msgs::Imu> consume_imu() override;

 private:
  Recording& files_;
  double seen_ = -1e300;
};

class RecordingLds final : public lds03_srf::LdsDevice {
 public:
  RecordingLds(lds03_srf::LdsDevice& inner, Recording& files) : inner_(inner), files_(files) {}
  void start() override { inner_.start(); }
  void stop() override { inner_.stop(); }
  void connect() override { inner_.connect(); }
  void disconnect() override { inner_.disconnect(); }
  [[nodiscard]] bool is_connected() const override { return inner_.is_connected(); }
  [[nodiscard]] std::optional<srf_engine::msgs::LaserScan> take_scan(double stamp) override;
  [[nodiscard]] std::uint64_t scans() const override { return inner_.scans(); }
  [[nodiscard]] std::uint64_t bad_packets() const override { return inner_.bad_packets(); }
  [[nodiscard]] double scan_age() const override { return inner_.scan_age(); }
  [[nodiscard]] const std::string& port() const override { return inner_.port(); }

 private:
  lds03_srf::LdsDevice& inner_;
  Recording& files_;
};

// 녹화 스위치: 서비스 "physforge/record" (msgs::String → msgs::String, 안은 JSON)
//   {"op": "state"} · {"op": "start", "name"} · {"op": "stop"} → {"on", "name", "seconds", "bytes", "error", "records": [이름…]}
//   {"op": "files", "name"} → {"files": [{"name", "size"}]}      {"op": "read", "name", "file", "offset"} → {"text", "next"}: 조금씩 가져간다
// 기록은 folder/<이름>/ 에 남고 지우지 않는다 (/dev/shm 이면 로봇을 다시 켤 때 없어진다)
inline constexpr const char* kRecordService = "physforge/record";

class RecordingService {
 public:
  RecordingService(srf_engine::Context& context, Recording& files, std::string folder);
  ~RecordingService() { service_.destroy(); }
  RecordingService(const RecordingService&) = delete;
  RecordingService& operator=(const RecordingService&) = delete;

 private:
  srf_engine::ServiceServer service_;
};

}  // namespace physforge_srf
