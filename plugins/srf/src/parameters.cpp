#include "physforge_srf/parameters.hpp"

#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <stdexcept>

namespace physforge_srf {
namespace {

using srf_simulator::Physics;

// 값 하나를 읽고 쓰는 자리
struct Slot {
  std::function<double()> get;
  std::function<void(double)> set;
  const char* unit = "";
  bool positive = false;  // 0 도 안 되는 값 (질량 · 반지름)
  bool any_sign = false;  // 음수도 되는 값 (자리)
};

Slot number(double& v, const char* unit, bool positive = false, bool any_sign = false) {
  return {[&v] { return v; }, [&v](double x) { v = x; }, unit, positive, any_sign};
}

mjsGeom* first_geom(mjsBody* body) { return body ? mjs_asGeom(mjs_firstChild(body, mjOBJ_GEOM, false)) : nullptr; }

mjsGeom* floor_geom(Physics& physics) {
  mjsBody* world = physics.world_body();
  for (mjsElement* e = mjs_firstChild(world, mjOBJ_GEOM, false); e != nullptr; e = mjs_nextChild(world, e, false)) {
    if (mjsGeom* g = mjs_asGeom(e); g != nullptr && g->type == mjGEOM_PLANE) return g;
  }
  return nullptr;
}

// 없는 이름 · 항목이면 get 이 빈 Slot
Slot find_slot(Physics& physics, const std::string& path) {
  const auto first = path.find('.'), last = path.rfind('.');
  if (first == std::string::npos || first == last) return {};
  const std::string kind = path.substr(0, first), name = path.substr(first + 1, last - first - 1), field = path.substr(last + 1);
  mjSpec* spec = physics.spec();
  if (kind == "joint") {
    mjsJoint* j = mjs_asJoint(mjs_findElement(spec, mjOBJ_JOINT, name.c_str()));
    if (j == nullptr || j->type == mjJNT_FREE) return {};
    const bool slide = j->type == mjJNT_SLIDE;
    if (field == "damping") return number(j->damping, slide ? "N*s/m" : "N*m*s/rad");
    if (field == "frictionloss") return number(j->frictionloss, slide ? "N" : "N*m");
    if (field == "armature") return number(j->armature, slide ? "kg" : "kg*m^2");
  } else if (kind == "geom") {
    mjsGeom* g = first_geom(mjs_findBody(spec, name.c_str()));
    if (g == nullptr) return {};
    if (field == "friction") return number(g->friction[0], "1");
    if (field == "radius" && (g->type == mjGEOM_SPHERE || g->type == mjGEOM_CYLINDER || g->type == mjGEOM_CAPSULE)) return number(g->size[0], "m", true);
  } else if (kind == "body") {
    mjsBody* b = mjs_findBody(spec, name.c_str());
    if (b == nullptr || name == "world") return {};
    if (field == "mass" && b->mass > 0.0) {
      return {[b] { return b->mass; },
              [b](double v) {
                const double ratio = v / b->mass;
                b->mass = v;
                for (double& i : b->inertia) i *= ratio;  // 안 쓰는 쪽은 0 · NaN 이라 그대로 남는다
                for (double& i : b->fullinertia) i *= ratio;
              },
              "kg", true};
    }
    static constexpr std::array<const char*, 3> kAxis{"x", "y", "z"};
    for (std::size_t i = 0; i < 3; ++i) {
      if (field == std::string("com_") + kAxis[i] && b->mass > 0.0 && std::isfinite(b->ipos[i])) return number(b->ipos[i], "m", false, true);
      if (field == std::string("pos_") + kAxis[i]) return number(b->pos[i], "m", false, true);
    }
  } else if (kind == "actuator") {
    mjsActuator* a = mjs_asActuator(mjs_findElement(spec, mjOBJ_ACTUATOR, name.c_str()));
    if (a == nullptr) return {};
    const mjsJoint* driven = mjs_asJoint(mjs_findElement(spec, mjOBJ_JOINT, mjs_getString(a->target)));
    const bool slide = driven != nullptr && driven->type == mjJNT_SLIDE;
    const bool position = a->biasprm[1] != 0.0;  // 위치 모터: gain = kp, bias = −kp·q − kv·q̇ / 속도 모터: gain = kv, bias = −kv·q̇
    if (field == "kp" && position) return {[a] { return a->gainprm[0]; }, [a](double v) { a->gainprm[0] = v; a->biasprm[1] = -v; }, slide ? "N/m" : "N*m/rad", true};
    if (field == "kv") return {[a] { return -a->biasprm[2]; }, [a, position](double v) { a->biasprm[2] = -v; if (!position) a->gainprm[0] = v; }, slide ? "N*s/m" : "N*m*s/rad", !position};
    if (field == "force" && a->forcelimited != mjLIMITED_FALSE) return {[a] { return a->forcerange[1]; }, [a](double v) { a->forcerange[0] = -v; a->forcerange[1] = v; }, slide ? "N" : "N*m", true};
    // 목표를 서서히 따라가는 1차 지연 (시정수). 정한 시간만큼 통째로 늦는 것은 여기 없다: MuJoCo 에 자리가 없어 명령을 주는 쪽에서 늦춘다
    if (field == "lag") return {[a] { return a->dyntype == mjDYN_FILTEREXACT ? a->dynprm[0] : 0.0; }, [a](double v) { a->dyntype = v > 0.0 ? mjDYN_FILTEREXACT : mjDYN_NONE; a->dynprm[0] = v; }, "s"};
  } else if (path == "world.floor.friction") {
    if (mjsGeom* g = floor_geom(physics)) return number(g->friction[0], "1");
  } else if (path == "world.contact.impratio") {  // 클수록 미끄러지기 전에 덜 흐른다. 마찰 계수와 함께 "덜 도는 양" 을 정한다
    return number(spec->option.impratio, "1", true);
  }
  return {};
}

Slot need_slot(Physics& physics, const std::string& path) {
  Slot slot = find_slot(physics, path);
  if (!slot.get) throw std::invalid_argument("모르는 값: " + path);
  return slot;
}

// 컴파일한다. 엔진은 자세 · 속도 · 명령만 새 모형으로 옮기고 모터의 1차 지연이 어디까지 따라왔는지 (act) 는 0 으로 되돌린다 → 이름으로 옮긴다.
// 지연이 새로 생긴 모터는 지금 명령에 다 따라온 것으로 둔다 (0 에서 시작하면 움직이던 바퀴가 덜컥 선다)
bool compile(Physics& physics, std::string& error) {
  std::map<std::string, double> followed;
  if (const mjModel* m = physics.model(); m != nullptr)
    for (int a = 0; a < m->nu; ++a)
      if (const char* name = mj_id2name(m, mjOBJ_ACTUATOR, a); name != nullptr && m->actuator_actnum[a] == 1) followed[name] = physics.data()->act[m->actuator_actadr[a]];
  if (!physics.compile(error)) return false;
  const mjModel* m = physics.model();
  mjData* d = physics.data();
  for (int a = 0; a < m->nu; ++a) {
    if (m->actuator_actnum[a] != 1) continue;
    const char* name = mj_id2name(m, mjOBJ_ACTUATOR, a);
    const auto it = followed.find(name != nullptr ? name : "");
    d->act[m->actuator_actadr[a]] = it != followed.end() ? it->second : d->ctrl[a];
  }
  mj_forward(m, d);
  return true;
}

std::string text(double v) {
  std::ostringstream out;
  out.precision(9);
  out << v;
  return out.str();
}

}  // namespace

std::vector<Parameter> list_parameters(Physics& physics) {
  std::vector<Parameter> out;
  const auto add = [&](const std::string& path) {
    if (const Slot slot = find_slot(physics, path); slot.get) out.push_back({path, slot.get(), slot.unit});
  };
  const auto names = [&](mjtObj type) {
    std::vector<std::string> result;
    for (mjsElement* e = mjs_firstElement(physics.spec(), type); e != nullptr; e = mjs_nextElement(physics.spec(), e)) {
      const mjString* name = type == mjOBJ_JOINT ? mjs_asJoint(e)->name : type == mjOBJ_BODY ? mjs_asBody(e)->name : mjs_asActuator(e)->name;
      if (const char* s = mjs_getString(name); s != nullptr && *s != '\0') result.emplace_back(s);
    }
    return result;
  };
  for (const auto& n : names(mjOBJ_JOINT)) for (const char* f : {"damping", "frictionloss", "armature"}) add("joint." + n + "." + f);
  for (const auto& n : names(mjOBJ_ACTUATOR)) for (const char* f : {"kp", "kv", "force", "lag"}) add("actuator." + n + "." + f);
  for (const auto& n : names(mjOBJ_BODY)) {
    for (const char* f : {"friction", "radius"}) add("geom." + n + "." + f);
    for (const char* f : {"mass", "com_x", "com_y", "com_z", "pos_x", "pos_y", "pos_z"}) add("body." + n + "." + f);
  }
  add("world.floor.friction");
  add("world.contact.impratio");
  return out;
}

double get_parameter(Physics& physics, const std::string& path) { return need_slot(physics, path).get(); }

void set_parameter(Physics& physics, const std::string& path, double value) {
  const Slot slot = need_slot(physics, path);
  if (!std::isfinite(value) || (!slot.any_sign && value < 0.0) || (slot.positive && value <= 0.0)) throw std::invalid_argument("못 쓰는 값: " + path + " = " + text(value));
  slot.set(value);
  physics.changed();
}

Report apply(Physics& physics, const srf_engine::Json& parameters) {
  Report report;
  if (parameters["format"].as_string() != "physforge.parameters") {
    report.error = "physforge.parameters 파일이 아니다";
    return report;
  }
  if (!parameters["accepted"].as_bool(false)) {
    report.error = "PhysForge 가 채택하지 않은 결과다 (accepted 가 true 가 아니다)";
    return report;
  }
  try {
    for (const auto& p : parameters["parameters"].as_array()) {
      const std::string path = p["path"].as_string();
      if (!p["apply"].as_bool(false)) {
        report.notes.push_back(path + ": 바꾸지 않음 (" + p["verdict"].as_string("apply 아님") + ")");
        continue;
      }
      if (path.rfind("command.", 0) == 0 || path.rfind("current.", 0) == 0) {  // 실행기만 아는 값 (srf_forward)
        report.notes.push_back(path + ": 시뮬레이터에 자리가 없어 넣지 않음");
        continue;
      }
      if (!p["value"].is_number()) throw std::invalid_argument("숫자가 아니다: " + path);
      const double before = get_parameter(physics, path), initial = p["initial"].as_double(before);
      if (std::abs(before - initial) > 1e-6 * std::max(1.0, std::abs(initial)))
        report.notes.push_back(path + ": 찾을 때의 처음 값 " + text(initial) + " 과 지금 값 " + text(before) + " 이 다르다");
      set_parameter(physics, path, p["value"].as_double());
      report.changes.push_back({path, before, p["value"].as_double()});
    }
    if (std::string error; !compile(physics, error)) throw std::invalid_argument("MuJoCo 가 받지 않는다: " + error);
    report.applied = true;
  } catch (const std::exception& e) {
    report.error = e.what();
    revert(physics, report);
    report.changes.clear();
  }
  return report;
}

Report apply_file(Physics& physics, const std::string& path) {
  std::ifstream in(path);
  std::stringstream buffer;
  buffer << in.rdbuf();
  const auto json = in ? srf_engine::Json::parse(buffer.str()) : std::nullopt;
  if (!json) {
    Report report;
    report.error = "읽지 못했다: " + path;
    return report;
  }
  return apply(physics, *json);
}

void revert(Physics& physics, const Report& report) {
  for (auto it = report.changes.rbegin(); it != report.changes.rend(); ++it) set_parameter(physics, it->path, it->before);
  if (std::string error; !compile(physics, error)) std::fprintf(stderr, "[physforge_srf] 되돌린 뒤 컴파일 실패: %s\n", error.c_str());
}

}  // namespace physforge_srf
