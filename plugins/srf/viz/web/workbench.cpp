#include "workbench.hpp"

#include <fcntl.h>
#include <fnmatch.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cctype>
#include <cerrno>
#include <ctime>
#include <fstream>
#include <functional>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>

extern char** environ;

namespace physforge_srf {
namespace {

using srf_engine::Json;
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

std::string environment(const char* name) {
  const char* value = std::getenv(name);
  return value == nullptr ? std::string() : std::string(value);
}

std::string read_text(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::stringstream out;
  out << in.rdbuf();
  return out.str();
}

std::optional<Json> read_json(const fs::path& path, const std::string& format) {
  auto json = Json::parse(read_text(path));
  return json && json->is_object() && (*json)["format"].as_string() == format ? json : std::nullopt;
}

std::vector<fs::path> entries(const fs::path& folder) {
  std::vector<fs::path> out;
  std::error_code error;
  for (fs::directory_iterator it(folder, error), end; !error && it != end; it.increment(error)) out.push_back(it->path());
  std::sort(out.begin(), out.end());
  return out;
}

// 화면에서 온 이름은 폴더 하나의 이름이어야 한다
std::string plain(const std::string& name) {
  if (name.empty() || name.front() == '.' || name.find_first_of("/\\") != std::string::npos || name.find('\0') != std::string::npos) throw std::invalid_argument("이름이 아니다: " + name);
  return name;
}

std::vector<std::string> split(const std::string& line) {
  std::vector<std::string> out;
  std::stringstream in(line);
  for (std::string cell; std::getline(in, cell, ',');) out.push_back(cell);
  if (!line.empty() && line.back() == ',') out.emplace_back();
  return out;
}

// 자식 프로세스 하나: 표준 출력은 한 줄씩 넘기고 표준 오류는 파일에. ROS 를 켠 터미널의 PYTHONPATH 는 PhysForge 의 파이썬에 섞이지 않게 뺀다
class Child {
 public:
  Child(const std::vector<std::string>& arguments, const fs::path& log) {
    int ends[2];
    if (::pipe(ends) != 0) throw std::runtime_error("파이프를 만들지 못했다");
    ::fcntl(ends[0], F_SETFD, FD_CLOEXEC);
    ::fcntl(ends[1], F_SETFD, FD_CLOEXEC);
    posix_spawn_file_actions_t files;
    posix_spawn_file_actions_init(&files);
    posix_spawn_file_actions_addopen(&files, 0, "/dev/null", O_RDONLY, 0);
    posix_spawn_file_actions_adddup2(&files, ends[1], 1);
    posix_spawn_file_actions_addopen(&files, 2, log.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
#if defined(__GLIBC__) && __GLIBC_PREREQ(2, 34)
    posix_spawn_file_actions_addclosefrom_np(&files, 3);  // 웹 서버의 소켓을 물려받으면 서버를 다시 못 켠다
#endif
    posix_spawnattr_t how;
    posix_spawnattr_init(&how);
    sigset_t none, usual;
    sigemptyset(&none);
    sigemptyset(&usual);
    for (const int s : {SIGINT, SIGTERM, SIGPIPE}) sigaddset(&usual, s);
    posix_spawnattr_setsigmask(&how, &none);
    posix_spawnattr_setsigdefault(&how, &usual);
    posix_spawnattr_setpgroup(&how, 0);
    posix_spawnattr_setflags(&how, POSIX_SPAWN_SETSIGMASK | POSIX_SPAWN_SETSIGDEF | POSIX_SPAWN_SETPGROUP);
    std::vector<char*> argv, envp;
    for (const std::string& a : arguments) argv.push_back(const_cast<char*>(a.c_str()));
    argv.push_back(nullptr);
    for (char** e = environ; *e != nullptr; ++e)
      if (const std::string_view v(*e); v.rfind("PYTHONPATH=", 0) != 0 && v.rfind("PYTHONHOME=", 0) != 0) envp.push_back(*e);
    envp.push_back(nullptr);
    const int failed = ::posix_spawnp(&pid_, argv[0], &files, &how, argv.data(), envp.data());
    posix_spawn_file_actions_destroy(&files);
    posix_spawnattr_destroy(&how);
    ::close(ends[1]);
    out_ = ends[0];
    if (failed != 0) {
      ::close(out_);
      throw std::runtime_error("띄우지 못했다: " + arguments[0] + " (" + std::string(::strerror(failed)) + ")");
    }
  }
  ~Child() { ::close(out_); }
  Child(const Child&) = delete;
  Child& operator=(const Child&) = delete;
  [[nodiscard]] int pid() const { return pid_; }

  // 끝날 때까지 읽는다. idle 은 0.2초마다: false 를 주면 묶음째 끝낸다
  // 출력을 닫고도 안 끝나는 것, 저만 끝나고 제 자식이 출력을 쥐고 있는 것이 있으므로 출력이 닫혔나가 아니라 끝났나를 본다
  int run(const std::function<void(const std::string&)>& line, const std::function<bool()>& idle) {
    std::string waiting;
    char buffer[4096];
    for (bool open = true, gone = false;;) {
      if (!gone) {
        if (!idle()) ::kill(-pid_, SIGKILL);
        siginfo_t end{};
        gone = ::waitid(P_PID, static_cast<id_t>(pid_), &end, WEXITED | WNOHANG | WNOWAIT) == 0 && end.si_pid == pid_;
        if (gone) ::kill(-pid_, SIGKILL);  // 남은 손자들. 아직 거두지 않아 번호가 다른 것에 쓰이지 않는다
      }
      pollfd ready{open ? out_ : -1, POLLIN, 0};
      if (::poll(&ready, 1, gone ? 0 : open ? 200 : 20) <= 0) {
        if (gone) break;
        continue;
      }
      const ssize_t n = ::read(out_, buffer, sizeof buffer);
      if (n < 0 && errno == EINTR) continue;
      if (n <= 0) {
        open = false;
        continue;
      }
      waiting.append(buffer, static_cast<std::size_t>(n));
      for (std::size_t at; (at = waiting.find('\n')) != std::string::npos; waiting.erase(0, at + 1)) line(waiting.substr(0, at));
    }
    if (!waiting.empty()) line(waiting);
    int status = 0;
    while (::waitpid(pid_, &status, 0) < 0 && errno == EINTR) {}
    return WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
  }

 private:
  pid_t pid_ = -1;
  int out_ = -1;
};

std::string last_line(const fs::path& path) {
  std::string out;
  std::stringstream in(read_text(path));
  for (std::string line; std::getline(in, line);)
    if (line.find_first_not_of(" \t\r") != std::string::npos) out = line;
  return out;
}

struct Setup {
  std::string name;
  fs::path file;
  Json json;
  bool example = false;
};

std::vector<Setup> setups(const fs::path& folder) {
  std::vector<Setup> out;
  for (const auto& [place, example] : {std::pair{folder / "setups", false}, std::pair{fs::path(PHYSFORGE_SRF_DIR) / "examples", true}})
    for (const fs::path& file : entries(place)) {
      if (file.extension() != ".json") continue;
      auto json = read_json(file, "physforge.identify");
      if (!json) continue;
      std::string name = file.stem().string();
      if (const auto at = name.rfind(".identify"); at != std::string::npos && at + 9 == name.size()) name.resize(at);
      if (std::none_of(out.begin(), out.end(), [&](const Setup& s) { return s.name == name; })) out.push_back({name, file, std::move(*json), example});  // 내 것이 예제보다 먼저다
    }
  return out;
}

std::string tidy(double v) {
  char text[40];
  std::snprintf(text, sizeof text, "%g", v);
  return text;
}

// 설정이 보는 움직임 (rot_* …) 가운데 고른 기록에 없는 종류는 뺀다: PhysForge 는 안 맞는 이름을 오타로 보고 멈춘다
Json present(const Json& patterns, const std::vector<std::string>& movements) {
  Json out = Json::array();
  for (const Json& p : patterns.as_array())
    if (std::any_of(movements.begin(), movements.end(), [&](const std::string& m) { return ::fnmatch(p.as_string().c_str(), m.c_str(), FNM_NOESCAPE) == 0; })) out.push(p);
  return out;
}
// 읽을 때는 이것으로: const 가 아닌 Json 은 없는 키를 읽기만 해도 null 로 만들고, 단계의 null 은 바깥 것을 덮는다
const Json& get(const Json& at, const char* key) { return at[key]; }

Json without(const Json& at, const std::string& key) {
  Json out = Json::object();
  for (const auto& [name, value] : at.as_object())
    if (name != key) out[name] = value;
  return out;
}

void only_present(Json& at, const std::vector<std::string>& movements) {
  if (!get(at, "segments").is_array()) return;
  Json kept = present(get(at, "segments"), movements);
  if (kept.as_array().empty()) throw std::invalid_argument("고른 기록에 이 설정이 보는 움직임이 없다: " + get(at, "segments").dump());
  at["segments"] = std::move(kept);
}

// 이름 무늬 (fnmatch) 의 글자로 읽히지 않게
std::string literal(const std::string& name) {
  std::string out;
  for (const char c : name) out += c == '*' || c == '?' || c == '[' ? std::string("[") + c + "]" : std::string(1, c);
  return out;
}

// 단계들. 바깥에 적은 찾을 값은 모든 단계에 쓰이고 (IDENTIFY_FORMAT 2-1) 이름이 없으면 차례가 이름이다: 단계마다 적어 두면 화면과 계산이 같은 것을 본다
Json stages_of(const Json& spec) {
  Json out = Json::array();
  for (Json stage : get(spec, "stages").as_array()) {
    if (get(stage, "name").as_string().empty()) stage["name"] = std::to_string(out.as_array().size() + 1);
    if (!get(stage, "unknowns").is_array() && get(spec, "unknowns").is_array()) stage["unknowns"] = get(spec, "unknowns");
    out.push(std::move(stage));
  }
  return out;
}

// 화면에서 고친 찾을 값들을 넣는다. 끈 값은 찾지 않고 처음 값으로 두고 (set) 계산한다
void edit_unknowns(Json& spec, const Json& edits) {
  Json off = Json::object();
  const auto edited = [&](const Json& list, const std::string& stage) {
    Json out = Json::array();
    for (Json one : list.as_array()) {
      const Json* edit = nullptr;
      for (const Json& e : edits.as_array())
        if (e["path"].as_string() == get(one, "path").as_string() && e["stage"].as_string() == stage) edit = &e;
      if (edit != nullptr) {
        for (const char* key : {"initial", "min", "max"}) {
          if ((*edit)[key].is_number()) one[key] = (*edit)[key].as_double();
          else if (edit->contains(key)) one = without(one, key);  // 화면에서 비웠다: 형식의 기본값으로 (시뮬의 지금 값 · 자동 범위)
        }
        const std::string path = get(one, "path").as_string();
        const Json &initial = get(one, "initial"), &also_all = get(one, "also");
        const double low = get(one, "min").as_double(-1e300), high = get(one, "max").as_double(1e300);
        if (!(low < high)) throw std::invalid_argument(path + ": 범위가 거꾸로다 (" + tidy(low) + " ~ " + tidy(high) + ")");
        if (initial.is_number() && (initial.as_double() < low || initial.as_double() > high)) throw std::invalid_argument(path + ": 처음 값 " + tidy(initial.as_double()) + " 이 범위 밖이다");
        if (!(*edit)["find"].as_bool(true)) {
          if (initial.is_number()) {
            off[path] = initial;
            for (const Json& also : also_all.as_array())
              off[also.is_string() ? also.as_string() : also["path"].as_string()] = initial.as_double() * (also.is_string() ? 1.0 : also["factor"].as_double(1.0));
          } else if (!also_all.as_array().empty()) {  // 처음 값을 안 적으면 모형의 지금 값이다: 짝을 얼마로 둘지 여기서는 모른다
            throw std::invalid_argument(path + ": 끄려면 처음 값을 적으세요 (함께 움직이는 값을 그 값에 맞춘다)");
          }
          continue;
        }
      }
      out.push(std::move(one));
    }
    return out;
  };
  bool any = false;
  if (get(spec, "stages").is_array()) {
    Json stages = Json::array();
    for (Json stage : get(spec, "stages").as_array()) {
      Json list = edited(get(stage, "unknowns"), get(stage, "name").as_string());
      if (list.as_array().empty()) continue;
      stage["unknowns"] = std::move(list), any = true;
      stages.push(std::move(stage));
    }
    spec["stages"] = std::move(stages);
  } else {
    Json list = edited(get(spec, "unknowns"), "");
    any = !list.as_array().empty();
    spec["unknowns"] = std::move(list);
  }
  if (!any) throw std::invalid_argument("찾을 값을 하나 이상 고르세요");
  // 단계에 적은 set 이 바깥 것을 덮으므로 (IDENTIFY_FORMAT 2-1) 단계마다 같은 값을 넣는다
  const auto fix = [&](Json& at) {
    Json set = get(at, "set").is_object() ? get(at, "set") : Json::object();
    for (const auto& [path, value] : off.as_object()) set[path] = value;
    if (!set.as_object().empty()) at["set"] = std::move(set);
  };
  fix(spec);
  if (get(spec, "stages").is_array()) {
    Json stages = Json::array();
    for (Json stage : get(spec, "stages").as_array()) fix(stage), stages.push(std::move(stage));
    spec["stages"] = std::move(stages);
  }
}

}  // namespace

Workbench::Workbench(WorkbenchOptions options) : command_(std::move(options.command)), forward_(std::move(options.forward)) {
  if (command_.empty()) {
    fs::path home = environment("PHYSFORGE");
    if (home.empty()) home = fs::path(PHYSFORGE_SRF_DIR).parent_path().parent_path();
    std::error_code error;
    if (fs::is_directory(home, error)) {
      const fs::path python = home / ".venv/bin/python";
      command_ = {fs::exists(python, error) ? python.string() : "python3", (home / "main.py").string()};
    } else {
      command_ = {home.string()};
    }
  }
  std::string folder = options.folder.empty() ? environment("PHYSFORGE_WORK") : options.folder;
  folder_ = fs::absolute(folder.empty() ? "physforge" : folder).lexically_normal();
  if (forward_.empty()) forward_ = environment("PHYSFORGE_SRF_FORWARD");
#ifdef PHYSFORGE_SRF_FORWARD
  if (forward_.empty()) forward_ = PHYSFORGE_SRF_FORWARD;
#endif
}

Workbench::~Workbench() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closing_ = true;
    if (pid_ > 0) ::kill(pid_, SIGTERM);
  }
  if (worker_.joinable()) worker_.join();
}

void Workbench::find_version() {
  if (checked_ && trouble_.empty()) return;
  checked_ = true, trouble_.clear();
  std::string text;
  try {
    const auto end = Clock::now() + std::chrono::seconds(20);
    std::vector<std::string> arguments = command_;
    arguments.push_back("--help");
    Child child(arguments, "/dev/null");
    const int exit = child.run([&](const std::string& line) { text += line + "\n"; }, [&] { return Clock::now() < end; });
    std::size_t at = text.find("PhysForge ");  // "PhysForge 0.2.0 …": 뒤에 숫자가 오는 곳
    while (at != std::string::npos && (at + 10 >= text.size() || std::isdigit(static_cast<unsigned char>(text[at + 10])) == 0)) at = text.find("PhysForge ", at + 1);
    if (exit != 0 || at == std::string::npos) throw std::runtime_error("PhysForge 가 아니거나 켜지지 않는다: " + command_.back());
    version_ = text.substr(at + 10, text.find_first_of(" \n", at + 10) - at - 10);
  } catch (const std::exception& e) {
    trouble_ = e.what();
  }
}

fs::path Workbench::result_folder(const std::string& name) const { return folder_ / "results" / plain(name); }

Json Workbench::state() {
  find_version();
  Json out = Json::object();
  out["ok"] = trouble_.empty(), out["error"] = trouble_, out["version"] = version_, out["program"] = command_.back(), out["folder"] = folder_.string();
  std::error_code error;
  out["forward"] = fs::exists(forward_, error) ? forward_ : std::string();

  Json records = Json::array();
  for (const fs::path& place : entries(folder_ / "measurements")) {
    const auto json = read_json(place / "measurement.json", "physforge.measurement");
    if (!json) continue;
    double seconds = 0.0;
    int fit = 0, holdout = 0;
    for (const Json& s : (*json)["segments"].as_array()) {
      const std::string use = s["use"].as_string("fit");
      if (use != "fit" && use != "holdout") continue;  // 안 쓰거나 아직 안 잰 움직임
      seconds += s["t1"].as_double() - s["t0"].as_double();
      ++(use == "holdout" ? holdout : fit);
    }
    Json one = Json::object();
    one["name"] = place.filename().string(), one["fit"] = fit, one["holdout"] = holdout, one["seconds"] = seconds;
    records.push(std::move(one));
  }
  out["measurements"] = std::move(records);

  Json plans = Json::array();
  for (const Setup& s : setups(folder_)) {
    Json one = Json::object(), unknowns = Json::array();
    const auto add = [&](const Json& list, const std::string& stage) {
      for (const Json& u : list.as_array()) {
        Json row = Json::object();
        row["stage"] = stage;
        for (const char* key : {"path", "initial", "min", "max", "also", "prior"})
          if (u.contains(key)) row[key] = u[key];
        unknowns.push(std::move(row));
      }
    };
    const Json stages = stages_of(s.json);
    for (const Json& stage : stages.as_array()) add(stage["unknowns"], stage["name"].as_string());
    if (stages.as_array().empty()) add(s.json["unknowns"], "");
    one["name"] = s.name, one["example"] = s.example, one["note"] = s.json["note"], one["unknowns"] = std::move(unknowns);
    plans.push(std::move(one));
  }
  out["setups"] = std::move(plans);

  Json results = Json::array();
  std::string active;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (run_.active) active = run_.name;
  }
  for (const fs::path& place : entries(folder_ / "results")) {
    if (!fs::exists(place / "identify.json", error) || place.filename() == active) continue;
    Json one = Json::object();
    one["name"] = place.filename().string();
    if (const auto json = read_json(place / "parameters.json", "physforge.parameters")) one["status"] = (*json)["status"], one["accepted"] = (*json)["accepted"];
    else {  // 결과가 없다: 까닭을 남기고 넘어졌거나, 멈춰서 이어 할 수 있거나
      const std::string said = last_line(place / "log.txt");
      const bool broken = said.rfind("오류", 0) == 0;
      one["status"] = broken ? "failed" : "stopped", one["accepted"] = false, one["error"] = broken ? said : std::string();
    }
    results.push(std::move(one));
  }
  out["results"] = std::move(results);
  return out;
}

Json Workbench::start(const Json& request) {
  if (progress()["active"].as_bool()) throw std::runtime_error("앞의 일이 아직 안 끝났다");  // 결과 폴더를 만들기 전에
  find_version();
  if (!trouble_.empty()) throw std::runtime_error(trouble_);
  std::string name = request["resume"].as_string();
  fs::path place;
  std::error_code error;
  if (!name.empty()) {
    place = result_folder(name);
    if (!fs::exists(place / "identify.json", error)) throw std::invalid_argument("이어 할 계산이 없다: " + name);
  } else {
    const std::string wanted = request["setup"].as_string();
    const auto all = setups(folder_);
    const auto found = std::find_if(all.begin(), all.end(), [&](const Setup& s) { return s.name == wanted; });
    if (found == all.end()) throw std::invalid_argument("설정이 없다: " + wanted);
    Json spec = found->json;
    if (get(spec, "stages").is_array()) spec["stages"] = stages_of(spec);
    edit_unknowns(spec, request["unknowns"]);  // 먼저: 찾을 값을 모두 끈 단계는 없어지므로 그 단계가 보던 움직임은 따지지 않는다

    Json files = Json::array(), chosen = Json::array();
    std::vector<const Json*> looks;      // 단계마다 보는 움직임의 무늬 (배열이 아니면 모두 본다)
    bool outer = get(spec, "stages").as_array().empty();  // 바깥에 적은 무늬를 보는 단계가 있나
    for (const Json& stage : get(spec, "stages").as_array()) {
      const bool own = get(stage, "segments").is_array();
      looks.push_back(&get(own ? stage : spec, "segments"));
      outer = outer || !own;
    }
    if (looks.empty()) looks.push_back(&get(spec, "segments"));
    std::vector<std::string> movements;  // "움직임" 과 "기록/움직임": 설정은 둘 가운데 하나로 부른다
    for (const Json& m : request["measurements"].as_array()) {
      const std::string record = plain(m["name"].as_string());
      const fs::path file = folder_ / "measurements" / record / "measurement.json";
      const auto json = read_json(file, "physforge.measurement");
      if (!json) throw std::invalid_argument("기록이 없다: " + record);
      files.push(file.string());
      const std::string label = (*json)["name"].as_string(record);
      std::vector<std::string> mine;
      for (const Json& s : (*json)["segments"].as_array())
        if (s["use"].as_string() != "ignore") mine.push_back(s["name"].as_string()), mine.push_back(label + "/" + s["name"].as_string());
      if (mine.empty() || std::none_of(looks.begin(), looks.end(), [&](const Json* look) { return !look->is_array() || !present(*look, mine).as_array().empty(); }))
        throw std::invalid_argument("이 설정이 볼 움직임이 없는 기록이다: " + record + " ('안 씀' 으로 바꾸세요)");
      movements.insert(movements.end(), mine.begin(), mine.end());
      if (m["use"].as_string() == "holdout") chosen.push(literal(label) + "/*");
    }
    if (files.as_array().empty()) throw std::invalid_argument("기록을 하나 이상 고르세요");
    spec["measurements"] = std::move(files);
    const auto pick = [&](Json& at, bool seen = true) {
      if (seen) only_present(at, movements);
      Json holdout = present(get(at, "holdout"), movements);
      for (const Json& one : chosen.as_array()) holdout.push(one);
      at["holdout"] = std::move(holdout);
    };
    pick(spec, outer);
    if (get(spec, "stages").is_array()) {
      Json stages = Json::array();
      for (Json stage : get(spec, "stages").as_array()) {
        if (get(stage, "holdout").is_array()) pick(stage);  // 단계에 적은 것은 바깥 것을 통째로 덮는다: 화면에서 고른 확인용이 거기에도 들어가야 한다
        else only_present(stage, movements);
        stages.push(std::move(stage));
      }
      spec["stages"] = std::move(stages);
    }

    // 파일을 결과 폴더로 옮기므로 그 파일 옆을 가리키던 자리를 온전한 자리로 바꾼다
    Json forward = get(spec, "forward");
    const fs::path beside = found->file.parent_path();
    if (get(forward, "type").as_string() == "external") {
      Json line = Json::array();
      for (const Json& word : get(forward, "command").as_array()) line.push(line.as_array().empty() && fs::path(word.as_string()).filename() == "srf_forward" && !fs::exists(beside / word.as_string(), error) ? Json(forward_) : word);
      forward["command"] = std::move(line);
      forward["cwd"] = (beside / get(forward, "cwd").as_string()).lexically_normal().string();
    } else if (get(forward, "case").is_string()) {
      forward["case"] = (beside / get(forward, "case").as_string()).lexically_normal().string();
    }
    spec["forward"] = std::move(forward);

    const std::time_t now = std::time(nullptr);
    std::tm local{};
    ::localtime_r(&now, &local);
    char stamp[32];
    std::strftime(stamp, sizeof stamp, "_%Y%m%d_%H%M%S", &local);
    name = wanted + stamp, place = result_folder(name);
    fs::create_directories(place.parent_path());
    if (!fs::create_directory(place)) throw std::runtime_error("같은 때에 이미 시작했다");
    std::ofstream out(place / "identify.json");
    out << spec.dump() << '\n';
    out.close();
    if (!out) throw std::runtime_error("쓰지 못했다: " + place.string());
  }

  std::vector<std::string> arguments = command_;
  for (const std::string& a : {std::string("identify"), (place / "identify.json").string(), std::string("-o"), place.string(), std::string("--progress"), std::string("jsonl")}) arguments.push_back(a);
  if (const auto jobs = request["jobs"].as_int(); jobs > 0) arguments.push_back("-j"), arguments.push_back(std::to_string(jobs));
  if (!request["resume"].as_string().empty()) arguments.push_back("--resume");
  begin("identify", name, "PhysForge 를 켭니다", [this, arguments = std::move(arguments), log = place / "log.txt"] { identify(arguments, log); });
  Json out = Json::object();
  out["name"] = name;
  return out;
}

void Workbench::begin(const std::string& kind, const std::string& name, const std::string& message, std::function<void()> work) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (run_.active) throw std::runtime_error("앞의 일이 아직 안 끝났다: " + run_.name);
    run_ = {};
    run_.kind = kind, run_.name = name, run_.active = true, run_.message = message;
  }
  if (worker_.joinable()) worker_.join();
  worker_ = std::thread([this, work = std::move(work)] {
    std::string trouble;
    try {
      work();
    } catch (const std::exception& e) {
      trouble = e.what();
    }
    std::lock_guard<std::mutex> lock(mutex_);
    run_.active = false;
    if (!trouble.empty() && run_.stopping) run_.message = "멈췄습니다";
    else if (!trouble.empty()) run_.message = "하지 못했습니다", run_.error = trouble;
  });
}

int Workbench::run_child(const std::vector<std::string>& arguments, const fs::path& log, const std::function<void(const std::string&)>& line) {
  Child child(arguments, log);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pid_ = child.pid();
    if (closing_ || run_.stopping) ::kill(pid_, SIGTERM);  // 띄우는 사이에 멈추라고 했다
  }
  std::optional<Clock::time_point> asked;
  const int exit = child.run(line, [&] {  // 웹 서버를 끄는데 5초 안에 안 멈추면 끊는다
    std::lock_guard<std::mutex> lock(mutex_);
    if (!closing_) return true;
    if (!asked) asked = Clock::now();
    return Clock::now() - *asked < std::chrono::seconds(5);
  });
  std::lock_guard<std::mutex> lock(mutex_);
  pid_ = -1;
  return exit;
}

void Workbench::identify(const std::vector<std::string>& arguments, const fs::path& log) {
  const int exit = run_child(arguments, log, [&](const std::string& line) {
    const auto parsed = Json::parse(line);
    if (!parsed || !parsed->is_object()) return;
    const Json& event = *parsed;
    std::lock_guard<std::mutex> lock(mutex_);
    const std::string kind = event["event"].as_string();
    if (event.contains("part")) run_.part = event["part"].as_string();
    if (kind == "stage") run_.stage = event["stage"].as_string(), run_.message = event["message"].as_string(), run_.fraction = -1.0;
    if (kind == "progress") {
      run_.points = event["points"].as_double(), run_.fraction = event["fraction"].as_double(-1.0);
      if (event["error"].is_number()) run_.history.push_back({run_.points, event["error"].as_double(), run_.part});
    }
    if (kind == "done") run_.accepted = event["accepted"].as_bool();
  });
  std::lock_guard<std::mutex> lock(mutex_);
  run_.exit = exit;
  if (exit == 0 || exit == 3) run_.message = run_.accepted ? "끝났습니다: 떼어 둔 기록에서도 나아졌습니다" : "끝났지만 채택하지 않았습니다";
  else if (run_.stopping) run_.message = "멈췄습니다. 이어 할 수 있습니다";
  else run_.message = "계산하지 못했습니다", run_.error = last_line(log);
}

void Workbench::fetch(const std::string& record, Ask ask) {
  std::error_code error;
  if (fs::exists(folder_ / "measurements" / plain(record), error)) throw std::invalid_argument("이미 가져온 기록이다: " + record);
  begin("fetch", record, "로봇에서 가져옵니다", [this, record, ask = std::move(ask)] { bring(record, ask); });
}

void Workbench::bring(const std::string& record, const Ask& ask) {
  const fs::path place = folder_ / "recordings" / record;
  if (!fs::exists(place)) {
    const fs::path draft = folder_ / "recordings/.incoming" / record;  // 다 받은 뒤에 제 이름을 준다. 점으로 시작하는 이름은 기록이 될 수 없다
    fs::remove_all(draft);                                             // 받다 만 것
    fs::create_directories(draft);
    Json request = Json::object();
    request["op"] = "files", request["name"] = record;
    const Json listed = ask(request);
    double all = 0.0, got = 0.0;
    for (const Json& file : listed["files"].as_array()) all += file["size"].as_double();
    request["op"] = "read";
    for (const Json& file : listed["files"].as_array()) {
      const std::string name = plain(file["name"].as_string());
      std::ofstream out(draft / name, std::ios::binary);
      request["file"] = name;
      for (std::int64_t offset = 0; offset < file["size"].as_int();) {
        request["offset"] = offset;
        const Json part = ask(request);
        const std::string text = part["text"].as_string();
        if (text.empty() || !(out << text)) throw std::runtime_error("다 받지 못했다: " + name);
        offset = part["next"].as_int(), got += static_cast<double>(text.size());
        std::lock_guard<std::mutex> lock(mutex_);
        if (closing_ || run_.stopping) throw std::runtime_error("멈췄다");
        run_.fraction = all > 0.0 ? got / all : 1.0;
      }
      out.close();
      if (!out) throw std::runtime_error("쓰지 못했다: " + (draft / name).string());
    }
    fs::rename(draft, place);
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    run_.fraction = -1.0, run_.message = "측정 파일로 바꿉니다";
  }
  const bool python = fs::path(command_[0]).filename().string().rfind("python", 0) == 0;  // numpy · scipy 가 있는 파이썬
  const fs::path log = place / "convert.log";
  std::string said;
  const int exit = run_child({python ? command_[0] : std::string("python3"), std::string(PHYSFORGE_SRF_DIR) + "/convert/recording.py", place.string(), "-o", (folder_ / "measurements").string()}, log, [&](const std::string& line) { said = line; });
  if (exit != 0) throw std::runtime_error(last_line(log));
  const auto at = said.find(": ");
  std::lock_guard<std::mutex> lock(mutex_);
  run_.exit = 0, run_.message = "가져왔습니다 — " + (at == std::string::npos ? said : said.substr(at + 2));
}

void Workbench::stop() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!run_.active) return;
  run_.stopping = true, run_.message = "멈추는 중입니다";
  if (pid_ > 0) ::kill(pid_, SIGINT);
}

Json Workbench::progress(std::size_t since) {
  std::lock_guard<std::mutex> lock(mutex_);
  Json out = Json::object(), history = Json::array();
  for (std::size_t i = since; i < run_.history.size(); ++i) {
    Json one = Json::array();
    one.push(run_.history[i].points), one.push(run_.history[i].error), one.push(run_.history[i].part);
    history.push(std::move(one));
  }
  out["kind"] = run_.kind, out["name"] = run_.name, out["active"] = run_.active, out["stopping"] = run_.stopping, out["accepted"] = run_.accepted, out["exit"] = run_.exit;
  out["stage"] = run_.stage, out["part"] = run_.part, out["message"] = run_.message, out["error"] = run_.error, out["points"] = run_.points;
  if (run_.fraction >= 0.0) out["fraction"] = run_.fraction;
  out["since"] = static_cast<std::int64_t>(since), out["history"] = std::move(history);
  return out;
}

Json Workbench::result(const std::string& name) const {
  const fs::path place = result_folder(name);
  auto json = read_json(place / "parameters.json", "physforge.parameters");
  if (!json) throw std::invalid_argument("결과가 없다: " + name);
  const auto setup_of = [](const std::string& folder) { return folder.size() > 16 ? folder.substr(0, folder.size() - 16) : folder; };  // 뒤의 _날짜_시각
  Json others = Json::array();
  for (const fs::path& other : entries(folder_ / "results")) {
    const std::string label = other.filename().string();
    if (label == name || setup_of(label) != setup_of(name)) continue;
    const auto its = read_json(other / "parameters.json", "physforge.parameters");
    if (!its) continue;
    Json one = Json::object(), values = Json::object();
    for (const Json& p : (*its)["parameters"].as_array())
      if (p["verdict"].as_string() == "determined") values[p["path"].as_string()] = p["value"];
    one["name"] = label, one["values"] = std::move(values);
    others.push(std::move(one));
  }
  (*json)["others"] = std::move(others);
  return *json;
}

Json Workbench::curve(const std::string& name, const std::string& segment, const std::string& column) const {
  std::ifstream in(result_folder(name) / "comparison.csv");
  std::string line;
  if (!std::getline(in, line)) throw std::invalid_argument("비교 그림이 없다: " + name);
  std::map<std::string, std::size_t> at;
  const auto head = split(line);
  for (std::size_t i = 0; i < head.size(); ++i) at[head[i]] = i;
  for (const char* need : {"segment", "use", "column", "unit", "t", "measured", "before", "after"})
    if (at.count(need) == 0) throw std::runtime_error(std::string("comparison.csv 에 ") + need + " 열이 없다");
  Json out = Json::object(), choices = Json::array();
  std::string seen, want_segment = segment, want_column = column, stage;
  Json lists[4] = {Json::array(), Json::array(), Json::array(), Json::array()};
  static constexpr const char* kLists[] = {"t", "measured", "before", "after"};
  while (std::getline(in, line)) {
    const auto cell = split(line);
    if (cell.size() < head.size()) continue;
    const std::string &s = cell[at["segment"]], &c = cell[at["column"]];
    if (std::string key = s + "\n" + c; key != seen) {  // 파일은 구간 · 열 차례로 이어진다
      seen = std::move(key);
      Json one = Json::object();
      one["segment"] = s, one["column"] = c, one["use"] = cell[at["use"]];
      choices.push(std::move(one));
      if (want_segment.empty()) want_segment = s;
      if (want_column.empty()) want_column = c;
    }
    if (s != want_segment || c != want_column) continue;
    if (at.count("stage") != 0) {  // 두 단계가 같은 열을 봤으면 앞 단계 것
      if (stage.empty()) stage = cell[at["stage"]];
      if (cell[at["stage"]] != stage) continue;
    }
    out["unit"] = cell[at["unit"]];
    for (int i = 0; i < 4; ++i) {
      const std::string& text = cell[at[kLists[i]]];
      char* end = nullptr;
      const double v = std::strtod(text.c_str(), &end);
      lists[i].push(end != text.c_str() && std::isfinite(v) ? Json(v) : Json());
    }
  }
  out["segment"] = want_segment, out["column"] = want_column, out["choices"] = std::move(choices);
  for (int i = 0; i < 4; ++i) out[kLists[i]] = std::move(lists[i]);
  return out;
}

}  // namespace physforge_srf
