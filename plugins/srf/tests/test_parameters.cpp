// 값 넣기 시험. 결과 파일을 인자로 주면 시험 대신 그 파일을 넣어 보고 무엇이 바뀌는지 적는다
//   읽고 쓰기 · 실제 모델에 반영 · 결과 파일 적용과 되돌리기 · 잘못된 파일은 아무것도 안 바꾼다
#include <cmath>
#include <cstdio>
#include <memory>

#include <srf_simulator/robots/robotis/turtlebot3_manipulation/turtlebot3_manipulation.hpp>
#include <srf_simulator/world.hpp>

#include "physforge_srf/parameters.hpp"

using namespace physforge_srf;
static int failed = 0;
static void check(bool ok, const char* what) {
  std::printf("%s %s\n", ok ? "통과" : "실패", what);
  failed += ok ? 0 : 1;
}
static bool near(double a, double b) { return std::abs(a - b) < 1e-9 * std::max(1.0, std::abs(b)); }
template <class F>
static bool throws(F f) {
  try { f(); } catch (const std::invalid_argument&) { return true; }
  return false;
}

int main(int argc, char** argv) {
  mju_user_warning = [](const char*) {};  // URDF 의 이름 없는 형상 경고
  srf_simulator::World world;
  auto& physics = world.enable_physics();
  using Robot = srf_simulator::robots::robotis::TurtleBot3Manipulation;
  auto* robot = static_cast<Robot*>(world.add(std::make_unique<Robot>(), srf_engine::msgs::Pose2D{1.0, 2.0, 0.5}));
  for (int i = 0; i < 500; ++i) world.step(0.002);

  if (argc > 1) {
    const Report r = apply_file(physics, argv[1]);
    std::printf(r.applied ? "넣음 %zu개\n" : "넣지 않음\n", r.changes.size());
    if (!r.error.empty()) std::printf("까닭: %s\n", r.error.c_str());
    for (const auto& c : r.changes) std::printf("%s: %.6g → %.6g\n", c.path.c_str(), c.before, c.after);
    for (const auto& n : r.notes) std::printf("알림 %s\n", n.c_str());
    return r.applied ? 0 : 1;
  }

  const auto list = list_parameters(physics);
  check(list.size() > 50, "값 목록");
  bool same = true;
  for (const auto& p : list) {  // 쓴 값이 그대로 읽히고, 처음 값을 다시 써도 모델이 받는다
    same = same && near(get_parameter(physics, p.path), p.value) && std::isfinite(p.value);
    set_parameter(physics, p.path, p.value);
  }
  std::string error;
  check(same && physics.compile(error), "목록의 모든 값을 읽고 다시 쓴다");

  const auto* m = physics.model();
  const int wheel = physics.joint("wheel_left_joint"), body = physics.body("link3"), motor = physics.actuator("wheel_left"), arm = physics.actuator("joint2");
  const double inertia = m->body_inertia[3 * body], mass = m->body_mass[body];
  set_parameter(physics, "joint.wheel_left_joint.damping", 0.08);
  set_parameter(physics, "geom.wheel_left_link.radius", 0.0325);
  set_parameter(physics, "body.link3.mass", 2.0 * mass);
  set_parameter(physics, "actuator.wheel_left.kv", 1.5);
  set_parameter(physics, "actuator.joint2.kp", 25.0);
  set_parameter(physics, "actuator.joint2.kv", 0.7);
  set_parameter(physics, "world.floor.friction", 0.2);
  check(physics.compile(error), "고친 값으로 컴파일");
  m = physics.model();
  check(near(m->dof_damping[m->jnt_dofadr[wheel]], 0.08), "관절 감쇠가 모델에 들어간다");
  check(near(m->geom_size[3 * m->body_geomadr[physics.body("wheel_left_link")]], 0.0325), "바퀴 반지름이 모델에 들어간다");
  check(near(m->body_mass[body], 2.0 * mass) && near(m->body_inertia[3 * body], 2.0 * inertia), "질량과 관성이 같은 비율로 바뀐다");
  check(near(m->actuator_gainprm[mjNGAIN * motor], 1.5) && near(m->actuator_biasprm[mjNBIAS * motor + 2], -1.5), "속도 모터 이득");
  check(near(m->actuator_gainprm[mjNGAIN * arm], 25.0) && near(m->actuator_biasprm[mjNBIAS * arm + 1], -25.0) && near(m->actuator_biasprm[mjNBIAS * arm + 2], -0.7), "위치 모터 이득");

  // 1차 지연: 속도 명령을 한 번에 주면 시정수에서 63 % 만 따라온다. 0 이면 지연이 없어진다
  set_parameter(physics, "actuator.wheel_left.lag", 0.1);
  set_parameter(physics, "world.contact.impratio", 5.0);
  world.step(0.002);
  m = physics.model();
  check(near(m->actuator_dynprm[mjNDYN * motor], 0.1) && m->na == 1 && near(m->opt.impratio, 5.0), "모터 1차 지연과 접촉 설정이 모델에 들어간다");
  set_parameter(physics, "actuator.wheel_left.lag", 0.0);
  world.step(0.002);
  m = physics.model();
  check(m->na == 0, "1차 지연 0 이면 없던 때와 같다");

  check(throws([&] { set_parameter(physics, "joint.없는관절.damping", 1.0); }), "모르는 이름은 오류");
  check(throws([&] { set_parameter(physics, "actuator.wheel_left.kp", 1.0); }), "속도 모터에는 kp 가 없다");
  check(throws([&] { set_parameter(physics, "body.link3.mass", 0.0); }) && throws([&] { set_parameter(physics, "world.floor.friction", -0.1); }) &&
            throws([&] { set_parameter(physics, "world.floor.friction", NAN); }), "못 쓰는 값은 오류");

  // 결과 파일
  const auto file = [](const char* accepted, const char* second) {
    return *srf_engine::Json::parse(std::string(R"({"format":"physforge.parameters","accepted":)") + accepted + R"(,"parameters":[
      {"path":"world.floor.friction","initial":0.3,"value":0.11,"verdict":"determined","apply":true},)" + second +
      R"({"path":"joint.joint1.damping","initial":0.05,"value":9,"verdict":"undetermined","apply":false}]})");
  };
  const double x = robot->pose.x, y = robot->pose.y;
  const Report good = apply(physics, file("true", ""));
  check(good.applied && good.changes.size() == 1 && near(get_parameter(physics, "world.floor.friction"), 0.11), "채택된 값만 들어간다");
  check(good.notes.size() == 2 && near(get_parameter(physics, "joint.joint1.damping"), 0.05), "결정 안 된 값은 그대로, 처음 값이 다르면 알린다");
  world.step(0.002);
  check(std::hypot(robot->pose.x - x, robot->pose.y - y) < 1e-3, "넣어도 로봇 자리가 그대로다");
  revert(physics, good);
  check(near(get_parameter(physics, "world.floor.friction"), 0.2), "되돌리기");
  const Report rejected = apply(physics, file("false", ""));
  check(!rejected.applied && !rejected.error.empty() && near(get_parameter(physics, "world.floor.friction"), 0.2), "채택 안 된 결과는 넣지 않는다");
  const Report broken = apply(physics, file("true", R"({"path":"joint.nope.damping","value":1,"apply":true},)"));
  check(!broken.applied && broken.changes.empty() && near(get_parameter(physics, "world.floor.friction"), 0.2), "하나라도 못 넣으면 모두 그대로");
  check(!apply_file(physics, "/없는/파일.json").applied, "없는 파일");

  // 1차 지연이 있는 모터가 도는 중에 값을 넣어도 · 거절돼도 · 되돌려도 어디까지 따라왔는지가 그대로다
  set_parameter(physics, "actuator.wheel_left.lag", 0.1);
  world.step(0.002);
  const auto left = [&] { return static_cast<std::size_t>(physics.model()->actuator_actadr[physics.actuator("wheel_left")]); };
  physics.data()->act[left()] = 3.0;
  const Report again = apply(physics, file("true", ""));
  const double kept = physics.data()->act[left()];
  revert(physics, again);
  const double back = physics.data()->act[left()];
  (void)apply(physics, file("true", R"({"path":"joint.nope.damping","value":1,"apply":true},)"));
  check(again.applied && near(kept, 3.0) && near(back, 3.0) && near(physics.data()->act[left()], 3.0), "모터의 지연 상태가 남는다");
  physics.data()->ctrl[physics.actuator("wheel_right")] = 2.0;
  const Report lagged = apply(physics, file("true", R"({"path":"actuator.wheel_right.lag","initial":0,"value":0.1,"apply":true},)"));
  check(lagged.applied && near(physics.data()->act[physics.model()->actuator_actadr[physics.actuator("wheel_right")]], 2.0), "새로 생긴 지연은 지금 명령에서 시작한다");
  std::printf("%s\n", failed ? "실패 있음" : "모두 통과");
  return failed ? 1 : 0;
}
