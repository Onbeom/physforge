// Sim2Real 탭의 일꾼 시험: 가짜 PhysForge (fake_physforge.py) 로 시작 · 진행 · 멈춤 · 이어 하기 · 결과 · 로봇에서 가져오기를 본다
//   test_workbench <fake_physforge.py>
#include <signal.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>

#include "workbench.hpp"

using physforge_srf::Workbench;
using srf_engine::Json;
namespace fs = std::filesystem;
static int failed = 0;
static void check(bool ok, const std::string& what) {
  std::printf("%s %s\n", ok ? "통과" : "실패", what.c_str());
  failed += ok ? 0 : 1;
}

namespace {

void write(const fs::path& path, const std::string& text) {
  fs::create_directories(path.parent_path());
  std::ofstream(path) << text;
}
Json read(const fs::path& path) {
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  return Json::parse(text.str()).value_or(Json());
}
char read_state(pid_t pid) {  // /proc 의 상태 글자 (Z = 끝났지만 아직 안 거둠)
  std::ifstream in("/proc/" + std::to_string(pid) + "/stat");
  std::string line;
  std::getline(in, line);
  const auto at = line.rfind(") ");
  return at == std::string::npos ? 'Z' : line[at + 2];
}
Json json(const std::string& text) { return Json::parse(text).value(); }

template <class Work>
std::string refused(Work&& work) {  // 거절한 까닭. 받아 줬으면 빈 글
  try {
    work();
  } catch (const std::exception& e) {
    return e.what();
  }
  return {};
}
bool has(const std::string& text, const char* part) { return text.find(part) != std::string::npos; }

Json wait(Workbench& bench) {
  for (int i = 0; i < 1000 && bench.progress()["active"].as_bool(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  return bench.progress();
}

const char* kSetup = R"({"format": "physforge.identify", "name": "%s", "note": "설명", "result": %s, "holdout": ["*/끝", "없는_*"], "segments": ["rot_*", "back_*"], "set": {"option.impratio": 2},
  "forward": {"type": "external", "command": ["build/srf_forward", "--free-delay"], "cwd": ".."},
  "measurements": ["없음"],
  "stages": [{"name": "몸", "unknowns": [{"path": "geom.a.friction", "also": ["geom.b.friction", {"path": "geom.c.friction", "factor": -2}], "initial": 1, "min": 0.3, "max": 1.5},
                                         {"path": "geom.a.radius", "initial": 0.033, "min": 0.03, "max": 0.036}]},
             {"name": "모터", "unknowns": [{"path": "actuator.a.kv", "initial": 2, "min": 0.3, "max": 6}]}]})";

std::string setup(const char* name, const char* result = "0.6") {
  char text[2048];
  std::snprintf(text, sizeof text, kSetup, name, result);
  return text;
}
std::string measurement(const char* name) {
  return std::string(R"({"format": "physforge.measurement", "name": ")") + name + R"(", "segments": [{"name": "rot_01", "t0": 1, "t1": 3.5, "use": "fit"}, {"name": "끝", "t0": 5, "t1": 6, "use": "holdout"}]})";
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) return 2;
  const fs::path root = fs::temp_directory_path() / ("physforge_workbench_" + std::to_string(::getpid()));
  const physforge_srf::WorkbenchOptions options{{"python3", argv[1]}, root.string(), "/어딘가/srf_forward"};
  for (const char* name : {"slow", "broken", "rejected", "stubborn", "deaf", "orphan"}) write(root / "setups" / (std::string(name) + ".identify.json"), setup(name));
  write(root / "setups/good.identify.json", setup("good"));
  // 단계 안에 확인용 · 고정값을 적은 설정: 단계 것이 바깥 것을 덮는다
  write(root / "setups/staged.json", R"({"format": "physforge.identify", "name": "good", "forward": {"type": "builtin"}, "set": {"geom.a.friction": 7, "option.x": 1}, "stages": [
    {"name": "몸", "holdout": [], "set": {"geom.a.friction": 9, "geom.b.friction": 8, "option.x": 2}, "unknowns": [{"path": "geom.a.friction", "also": [{"path": "geom.b.friction", "factor": 2}], "initial": 1}, {"path": "geom.a.radius", "initial": 1}]},
    {"name": "모터", "unknowns": [{"path": "actuator.a.kv", "also": ["actuator.b.kv"]}]}]})");
  // 바깥에 적은 찾을 값을 단계가 물려받고, 바깥의 움직임 무늬는 어느 단계도 안 본다
  write(root / "setups/inherited.json", R"({"format": "physforge.identify", "name": "good", "forward": {"type": "builtin"}, "segments": ["없는_*"], "unknowns": [{"path": "joint.a.damping", "initial": 1}],
    "stages": [{"segments": ["rot_*"]}, {"name": "모터", "segments": ["rot_*"], "unknowns": [{"path": "actuator.a.kv", "initial": 2}]}]})");
  write(root / "setups/leaving.json", R"({"format": "physforge.identify", "name": "good", "forward": {"type": "builtin"}, "segments": ["없는_*"], "stages": [
    {"name": "몸", "segments": ["rot_*"], "unknowns": [{"path": "joint.a.damping", "initial": 1, "min": 0.1, "max": 10}]}, {"name": "모터", "unknowns": [{"path": "actuator.a.kv", "initial": 2}]}]})");
  write(root / "setups/메모.json", "{}");
  write(root / "measurements/run1/measurement.json", measurement("첫 기록"));
  write(root / "measurements/run2/measurement.json", measurement("run2"));
  write(root / "measurements/run3/measurement.json", measurement("이상한[1]*"));
  write(root / "measurements/팔만/measurement.json", R"({"format": "physforge.measurement", "segments": [{"name": "arm_01", "t0": 0, "t1": 1}]})");
  write(root / "measurements/안 씀/measurement.json", R"({"format": "physforge.measurement", "segments": [{"name": "rot_01", "t0": 0, "t1": 1, "use": "ignore"}, {"name": "rot_02", "t0": 0, "t1": 1, "use": "candidate"}]})");
  write(root / "measurements/빈/measurement.json", "{");
  ::setenv("PYTHONPATH", "/opt/ros/섞이면_안_됨", 1);

  {
    Workbench bench(options);
    const Json state = bench.state();
    check(state["ok"].as_bool() && state["version"].as_string() == "9.8.7", "PhysForge 의 판을 읽는다");
    check(state["measurements"].as_array().size() == 5 && state["measurements"].as_array()[0]["seconds"].as_double() == 3.5 && state["measurements"].as_array()[0]["holdout"].as_int() == 1, "기록 목록: 깨진 파일은 빼고 움직임 · 시간을 센다");
    for (const Json& m : state["measurements"].as_array())
      if (m["name"].as_string() == "안 씀") check(m["fit"].as_int() == 0 && m["holdout"].as_int() == 0 && m["seconds"].as_double() == 0.0, "안 쓰는 움직임 · 아직 안 잰 움직임은 세지 않는다");
    int mine = 0, examples = 0;
    for (const Json& s : state["setups"].as_array()) (s["example"].as_bool() ? examples : mine) += 1;
    check(mine == 10 && examples >= 1, "설정 목록: 내 것과 예제");

    const auto start = [&](const std::string& rest) { return bench.start(json(R"({"setup": "good", "measurements": [{"name": "run1", "use": "fit"}, {"name": "run2", "use": "holdout"}])" + rest + "}")); };
    check(has(refused([&] { bench.start(json(R"({"setup": "없다", "measurements": [{"name": "run1"}]})")); }), "설정이 없다"), "없는 설정은 거절");
    check(has(refused([&] { bench.start(json(R"({"setup": "good", "measurements": []})")); }), "하나 이상"), "기록을 안 고르면 거절");
    check(has(refused([&] { bench.start(json(R"({"setup": "good", "measurements": [{"name": "../../etc"}]})")); }), "이름이 아니다"), "폴더 밖을 가리키는 기록 이름은 거절");
    check(has(refused([&] { (void)bench.result("../setups"); }), "이름이 아니다") && has(refused([&] { (void)bench.curve("..", "", ""); }), "이름이 아니다"), "폴더 밖을 가리키는 결과 이름은 거절");
    check(has(refused([&] { start(R"(, "unknowns": [{"path": "geom.a.friction", "stage": "몸", "min": 2}])"); }), "거꾸로"), "뒤집힌 범위는 거절");
    check(has(refused([&] { start(R"(, "unknowns": [{"path": "geom.a.friction", "stage": "몸", "initial": 1.6}])"); }), "범위 밖"), "범위 밖의 처음 값은 거절");
    check(has(refused([&] { start(R"(, "unknowns": [{"path": "geom.a.friction", "stage": "몸", "find": false}, {"path": "geom.a.radius", "stage": "몸", "find": false}, {"path": "actuator.a.kv", "stage": "모터", "find": false}])"); }), "찾을 값"), "찾을 값을 모두 끄면 거절");
    check(has(refused([&] { bench.start(json(R"({"setup": "good", "measurements": [{"name": "팔만"}]})")); }), "움직임이 없는 기록"), "설정이 보는 움직임이 하나도 없는 기록은 거절");
    write(root / "measurements/빈손/measurement.json", R"({"format": "physforge.measurement", "name": "빈손", "segments": [{"name": "rot_01", "t0": 0, "t1": 1, "use": "ignore"}]})");
    for (const char* name : {"빈손", "팔만"})
      check(has(refused([&] { bench.start(json(std::string(R"({"setup": "good", "measurements": [{"name": "run1"}, {"name": ")") + name + R"(", "use": "holdout"}]})")); }), "움직임이 없는 기록"), std::string("볼 움직임이 없는 기록을 고르면 어느 것인지 알린다: ") + name);
    fs::remove_all(root / "measurements/빈손");
    check(!fs::exists(root / "results") || fs::is_empty(root / "results"), "거절한 계산은 폴더를 남기지 않는다");

    const std::string name = start(R"(, "jobs": 3, "unknowns": [{"path": "geom.a.friction", "stage": "몸", "find": false, "initial": 0.8}, {"path": "geom.a.radius", "stage": "몸", "find": true, "max": 0.035}])")["name"].as_string();
    const Json done = wait(bench);
    const Json spec = read(root / "results" / name / "identify.json"), seen = read(root / "results" / name / "seen.json");
    check(done["accepted"].as_bool() && done["exit"].as_int() == 0 && done["history"].as_array().size() == 4 && done["history"].as_array()[3].as_array()[2].as_string() == "모터", "끝까지 돌고 오차 이력이 남는다");
    check(bench.progress(3)["history"].as_array().size() == 1 && bench.progress(9)["history"].as_array().empty(), "이력은 달라는 자리부터 준다");
    check(spec["set"]["geom.a.friction"].as_double() == 0.8 && spec["set"]["geom.b.friction"].as_double() == 0.8 && spec["set"]["geom.c.friction"].as_double() == -1.6 && spec["set"]["option.impratio"].as_int() == 2, "끈 값은 짝까지 처음 값으로 고정하고 있던 고정값은 둔다");
    check(spec["stages"].as_array()[0]["unknowns"].as_array().size() == 1 && spec["stages"].as_array()[0]["unknowns"].as_array()[0]["max"].as_double() == 0.035 && spec["stages"].as_array().size() == 2, "고친 범위가 들어가고 끈 값은 찾을 값에서 빠진다");
    check(spec["segments"].dump() == R"(["rot_*"])", "기록에 없는 종류의 움직임은 뺀다");
    check(spec["holdout"].dump() == R"(["*/끝","run2/*"])" && spec["measurements"].as_array().size() == 2, "확인용 기록은 통째로 떼어 둔다");
    check(spec["forward"]["command"].as_array()[0].as_string() == "/어딘가/srf_forward" && spec["forward"]["command"].as_array()[1].as_string() == "--free-delay" && fs::path(spec["forward"]["cwd"].as_string()).is_absolute(), "시뮬 실행기의 자리를 채운다");
    const Json argv_seen = seen["argv"];
    check(argv_seen.as_array().back().as_string() == "3" && seen["pythonpath"].is_null() && seen["group"].as_bool(), "동시 계산 수를 넘기고 ROS 의 PYTHONPATH 는 뺀다");
    check(seen["open"].as_array().size() <= 5, "웹 서버의 소켓을 물려주지 않는다");  // 0 · 1 · 2 와 가짜가 스스로 연 것

    const auto staged = [&](const std::string& rest) { return bench.start(json(R"({"setup": "staged", "measurements": [{"name": "run1", "use": "fit"}, {"name": "run3", "use": "holdout"}])" + rest + "}"))["name"].as_string(); };
    const std::string layered = staged(R"(, "unknowns": [{"path": "geom.a.friction", "stage": "몸", "find": false}])");
    wait(bench);
    const Json put = read(root / "results" / layered / "identify.json"), body = put["stages"].as_array()[0], after = put["stages"].as_array()[1];
    check(body["set"].dump() == Json::parse(R"({"geom.a.friction": 1, "geom.b.friction": 2, "option.x": 2})")->dump() && put["set"]["geom.a.friction"].as_double() == 1.0 && put["set"]["option.x"].as_int() == 1 && after["set"]["geom.b.friction"].as_double() == 2.0,
          "끈 값은 단계에 적힌 고정값도 이긴다: " + body["set"].dump());
    check(body["holdout"].dump() == R"(["이상한[[]1][*]/*"])" && put["holdout"].dump() == body["holdout"].dump() && !after.contains("holdout"), "고른 확인용 기록은 단계에도 들어가고, 이름의 * [ 는 글자 그대로다: " + body["holdout"].dump());
    check(!has(put.dump(), "null") && !has(spec.dump(), "null"), "설정에 없던 항목을 빈 값으로 만들지 않는다 (단계의 빈 값은 바깥 것을 덮는다)");
    check(has(refused([&] { staged(R"(, "unknowns": [{"path": "actuator.a.kv", "stage": "모터", "find": false}])"); }), "처음 값을 적으세요"), "처음 값을 모르는 채로 짝이 있는 값을 끄면 거절");

    for (const Json& s : state["setups"].as_array())
      if (s["name"].as_string() == "inherited") check(s["unknowns"].as_array().size() == 2 && s["unknowns"].as_array()[0]["stage"].as_string() == "1", "바깥에 적은 찾을 값은 물려받는 단계의 것으로 보인다: " + s["unknowns"].dump());
    const std::string heir = bench.start(json(R"({"setup": "inherited", "measurements": [{"name": "run1"}], "unknowns": [{"path": "joint.a.damping", "stage": "1", "initial": 3}, {"path": "actuator.a.kv", "stage": "모터", "find": false}]})"))["name"].as_string();
    wait(bench);
    const Json given = read(root / "results" / heir / "identify.json");
    check(given["stages"].as_array().size() == 1 && given["stages"].as_array()[0]["unknowns"].as_array().size() == 1 && given["stages"].as_array()[0]["unknowns"].as_array()[0]["path"].as_string() == "joint.a.damping" && given["stages"].as_array()[0]["unknowns"].as_array()[0]["initial"].as_double() == 3.0 && given["stages"].as_array()[0]["segments"].dump() == R"(["rot_*"])",
          "단계가 물려받은 찾을 값도 고치고, 아무 단계도 안 보는 바깥 무늬로는 거절하지 않는다: " + given["stages"].dump());

    // 화면에서 비운 칸은 형식의 기본값으로 돌아간다 · 모두 꺼서 없어질 단계가 보던 움직임은 없어도 된다
    const std::string cleared = bench.start(json(R"({"setup": "leaving", "measurements": [{"name": "run1"}], "unknowns": [{"path": "joint.a.damping", "stage": "몸", "initial": null, "min": null, "max": 5}, {"path": "actuator.a.kv", "stage": "모터", "find": false}]})"))["name"].as_string();
    wait(bench);
    const Json bare = read(root / "results" / cleared / "identify.json"), kept = bare["stages"].as_array().at(0)["unknowns"].as_array().at(0);
    check(!kept.contains("initial") && !kept.contains("min") && kept["max"].as_double() == 5.0 && kept["path"].as_string() == "joint.a.damping", "비운 처음 값 · 범위는 옛 숫자로 남지 않는다: " + kept.dump());
    check(bare["stages"].as_array().size() == 1 && !has(bare.dump(), "null"), "끈 단계가 보던 움직임이 없다고 거절하지 않는다");

    std::this_thread::sleep_for(std::chrono::milliseconds(1100));  // 결과 이름은 초까지다
    write(root / "setups/good.identify.json", setup("good", "0.7"));
    const std::string second = start("")["name"].as_string();
    check(has(refused([&] { start(""); }), "안 끝났다") || !bench.progress()["active"].as_bool(), "한 번에 하나만 돈다");
    wait(bench);
    const Json result = bench.result(second);
    check(result["others"].as_array().size() == 1 && result["others"].as_array()[0]["values"]["geom.a.friction"].as_double() == 0.6 && !result["others"].as_array()[0]["values"].contains("geom.a.radius"), "같은 설정의 다른 풀이 값을 붙인다 (안 정해진 값은 빼고)");
    const Json first = bench.curve(second, "", ""), motor = bench.curve(second, "run2/b", "q");
    check(first["segment"].as_string() == "run1/a" && first["column"].as_string() == "x" && first["choices"].as_array().size() == 4 && first["before"].as_array()[1].is_null() && first["measured"].as_array()[2].as_double() == 2.0, "곡선: 고르지 않으면 첫 움직임, 빈 값은 끊는다");
    check(motor["t"].as_array().size() == 3 && motor["after"].as_array()[0].as_double() == 0.25 && motor["unit"].as_string() == "rad", "두 단계가 같은 열을 봤으면 하나만 그린다");
  }
  {
    Workbench bench(options);
    const auto run = [&](const char* name) { return bench.start(json(std::string(R"({"setup": ")") + name + R"(", "measurements": [{"name": "run1"}]})"))["name"].as_string(); };
    const auto listed_as = [&](const std::string& name) {
      const Json state = bench.state();
      for (const Json& r : state["results"].as_array())
        if (r["name"].as_string() == name) return r["status"].as_string() + r["error"].as_string();
      return std::string("없음");
    };
    const std::string fell = run("broken");
    const Json broken = wait(bench);
    check(broken["exit"].as_int() == 2 && has(broken["error"].as_string(), "열이 없다") && has(listed_as(fell), "failed오류: 기록의 열이"), "실패하면 까닭을 보이고 목록에도 남긴다");
    const std::string rejected = run("rejected");
    check(!wait(bench)["accepted"].as_bool() && !bench.result(rejected)["accepted"].as_bool() && bench.progress()["error"].as_string().empty(), "채택 안 한 결과는 오류가 아니다");

    const std::string slow = run("slow");
    for (int i = 0; i < 300 && bench.progress()["history"].as_array().size() < 4; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    check(bench.progress()["active"].as_bool() && listed_as(slow) == "없음", "도는 계산은 결과 목록에 없다");
    bench.stop();
    const Json stopped = wait(bench);
    check(stopped["exit"].as_int() == 1 && stopped["error"].as_string().empty() && listed_as(slow) == "stopped", "멈춘 계산은 이어 할 수 있게 남는다");
    bench.start(json(R"({"resume": ")" + slow + "\"}"));
    check(wait(bench)["accepted"].as_bool() && bench.result(slow)["accepted"].as_bool(), "이어서 끝낸다");

    // 로봇에서 가져오기: 조각으로 받고, 도중에 끊기면 반쪽을 기록으로 치지 않는다
    const std::string big(3u << 20, 'x');
    int asked = 0;
    const auto robot = [&](bool cut) {
      return [&, cut](const Json& request) {
        ++asked;
        if (request["op"].as_string() == "files") return json(R"({"files": [{"name": "state.csv", "size": 3145728}, {"name": "command.csv", "size": 4}]})");
        const auto offset = static_cast<std::size_t>(request["offset"].as_int());
        if (cut && offset > 0) throw std::runtime_error("로봇이 끊겼다");
        const std::string all = request["file"].as_string() == "state.csv" ? big : "t,v\n", part = all.substr(offset, 1u << 20);
        Json reply = Json::object();
        reply["text"] = part, reply["next"] = static_cast<std::int64_t>(offset + part.size());
        return reply;
      };
    };
    bench.fetch("새기록", robot(true));
    check(has(wait(bench)["error"].as_string(), "끊겼다") && !fs::exists(root / "recordings/새기록"), "받다가 끊기면 기록으로 치지 않는다");
    bench.fetch("새기록", robot(false));
    const Json fetched = wait(bench);
    check(fs::exists(root / "recordings/새기록/state.csv") && fs::file_size(root / "recordings/새기록/state.csv") == big.size() && fs::file_size(root / "recordings/새기록/command.csv") == 4, "다시 하면 조각을 이어 온전히 받는다");
    check(!fetched["error"].as_string().empty(), "바꾸지 못한 기록은 까닭을 보인다: " + fetched["error"].as_string());
    check(has(refused([&] { bench.fetch("run1", robot(false)); }), "이미"), "있는 기록은 덮어쓰지 않는다");
    check(has(refused([&] { bench.fetch("../x", robot(false)); }), "이름이 아니다"), "폴더 밖을 가리키는 이름은 거절");

    bench.fetch("다른.part", robot(false));  // 받는 동안의 폴더와 헷갈릴 만한 이름도 그대로 기록이다
    wait(bench);
    write(root / "recordings/다른.part/표시", "그대로");
    bench.fetch("다른", robot(true));
    wait(bench);
    write(root / "recordings/.incoming/다른/남은 것", "앞에서 받다 만 것");
    bench.fetch("다른", robot(false));
    wait(bench);
    check(fs::exists(root / "recordings/다른.part/표시") && fs::exists(root / "recordings/다른/command.csv") && !fs::exists(root / "recordings/다른/남은 것") && has(refused([&] { bench.fetch(".incoming", robot(false)); }), "이름이 아니다"), "받다 만 것이 다른 기록과 섞이지 않는다");

    const std::string left = run("orphan");
    check(wait(bench)["accepted"].as_bool(), "계산이 남긴 자식이 출력을 쥐고 있어도 끝난다");
    pid_t orphan = 0;
    std::ifstream(root / "results" / left / "orphan") >> orphan;
    for (int i = 0; i < 100 && ::kill(orphan, 0) == 0 && read_state(orphan) != 'Z'; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    check(orphan > 0 && (::kill(orphan, 0) != 0 || read_state(orphan) == 'Z'), "남은 자식은 끊는다");
    std::chrono::steady_clock::time_point closing;
    {
      Workbench other(options);
      other.start(json(R"({"setup": "deaf", "measurements": [{"name": "run1"}]})"));
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      closing = std::chrono::steady_clock::now();
    }
    check(std::chrono::steady_clock::now() - closing < std::chrono::seconds(8), "출력을 닫고 버티는 계산이 있어도 웹 서버가 꺼진다");

    run("stubborn");
    for (int i = 0; i < 300 && bench.progress()["history"].as_array().empty(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }  // 말을 안 듣는 계산이 도는 채로 웹 서버를 끈다
  check(true, "웹 서버를 끄면 말을 안 듣는 계산도 끊는다");
  {
    Workbench none({{(root / "없는_프로그램").string()}, root.string(), ""});
    check(!none.state()["ok"].as_bool() && !none.state()["error"].as_string().empty(), "PhysForge 가 없으면 까닭을 보인다");
  }
  fs::remove_all(root);
  std::printf("%s\n", failed == 0 ? "모두 통과" : "실패가 있다");
  return failed == 0 ? 0 : 1;
}
