#pragma once

// Sim2Real 탭의 일꾼: 작업 폴더의 기록 · 설정 · 결과를 읽고, PhysForge 역계산을 자식 프로세스로 띄운다. 웹과는 상관없다 (JSON 을 주고받을 뿐).
//
// 작업 폴더
// 작업 폴더 안의 링크는 따라간다 (큰 기록을 다른 디스크에 둘 수 있게). 이름으로는 폴더 밖을 가리킬 수 없다
//   recordings/<기록>/*.csv                로봇의 녹화 (recorder.hpp) 를 그대로 가져온 것 (받는 동안은 recordings/.incoming/)
//   measurements/<기록>/measurement.json   convert/ 가 만든 측정 파일
//   setups/*.json                          무엇을 찾을지 (physforge.identify). 이 저장소의 examples/ 도 목록에 나온다
//   results/<설정>_<때>/                    identify.json (돌린 그대로) · log.txt · parameters.json · comparison.csv

#include <filesystem>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <srf_engine/util/json.hpp>

namespace physforge_srf {

struct WorkbenchOptions {
  std::vector<std::string> command;  // PhysForge 명령줄. 비우면 환경 변수 PHYSFORGE (실행 파일 또는 main.py 가 있는 폴더), 그것도 없으면 이 폴더를 품은 PhysForge
  std::string folder;                // 작업 폴더. 비우면 환경 변수 PHYSFORGE_WORK, 그것도 없으면 ./physforge
  std::string forward;               // srf_forward. 비우면 환경 변수 PHYSFORGE_SRF_FORWARD, 그것도 없으면 함께 빌드한 것
};

class Workbench {
 public:
  using Json = srf_engine::Json;
  explicit Workbench(WorkbenchOptions options = {});
  ~Workbench();  // 돌던 계산은 멈춘다 (이어 할 수 있게 남는다)
  Workbench(const Workbench&) = delete;
  Workbench& operator=(const Workbench&) = delete;

  // 못 하는 일이면 까닭을 담아 std::runtime_error · std::invalid_argument
  [[nodiscard]] Json state();                         // PhysForge 판 · 기록 · 설정 · 결과 목록
  Json start(const Json& request);                    // {setup, measurements: [{name, use: "fit"|"holdout"}], unknowns: [{path, stage, find, initial, min, max}], jobs} 또는 {resume: 결과 이름}
  void stop();                                        // 계산한 것은 남는다
  // 로봇의 녹화를 가져와 측정 파일로 바꾼다. ask = 로봇의 "physforge/record" 서비스에 묻는 일
  using Ask = std::function<Json(const Json&)>;
  void fetch(const std::string& record, Ask ask);
  [[nodiscard]] Json progress(std::size_t since = 0);  // 지금 계산. history 는 since 번째부터
  [[nodiscard]] Json result(const std::string& name) const;  // parameters.json + 같은 설정의 다른 풀이가 낸 값 (others)
  [[nodiscard]] Json curve(const std::string& name, const std::string& segment, const std::string& column) const;  // 잰 것 · 처음 모형 · 바꾼 모형

 private:
  struct Run {
    std::string kind, name, stage, part, message, error;
    bool active = false, stopping = false, accepted = false;
    int exit = -1;
    double points = 0.0, fraction = -1.0;
    struct Point { double points, error; std::string part; };
    std::vector<Point> history;
  };
  void begin(const std::string& kind, const std::string& name, const std::string& message, std::function<void()> work);  // 한 번에 하나
  void identify(const std::vector<std::string>& arguments, const std::filesystem::path& log);
  void bring(const std::string& record, const Ask& ask);
  int run_child(const std::vector<std::string>& arguments, const std::filesystem::path& log, const std::function<void(const std::string&)>& line);
  void find_version();
  [[nodiscard]] std::filesystem::path result_folder(const std::string& name) const;

  std::vector<std::string> command_;
  std::filesystem::path folder_;
  std::string forward_, version_, trouble_;
  bool checked_ = false;
  mutable std::mutex mutex_;  // run_ · pid_ · closing_
  Run run_;
  int pid_ = -1;
  bool closing_ = false;
  std::thread worker_;
};

}  // namespace physforge_srf
