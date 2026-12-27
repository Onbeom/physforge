#pragma once

// PhysForge 가 찾은 물리 값을 SRF 시뮬레이터 (MuJoCo) 에 넣는다. srf-simulator 는 고치지 않는다 — 공개된 Physics::spec() 만 쓴다.
//
// 값의 이름 (경로) = 종류.이름.항목
//   joint.<관절>.damping | frictionloss | armature      점성 · 쿨롱 마찰 · 회전자 관성
//   geom.<몸>.friction | radius                         그 몸의 첫 형상 (바퀴 · 캐스터)
//   body.<몸>.mass | com_x|y|z | pos_x|y|z              mass 는 관성도 같은 비율로 바꾼다 (모양은 그대로라고 본다)
//   actuator.<모터>.kp | kv | force                     kp 는 위치 모터만, force 는 힘 한계 (±)
//   world.floor.friction
// 이름은 MuJoCo 이름 그대로다. 한 월드의 둘째 로봇부터는 앞머리가 붙는다 ("r2_wheel_left_joint").

#include <string>
#include <vector>

#include <srf_engine/util/json.hpp>
#include <srf_simulator/physics.hpp>

namespace physforge_srf {

struct Parameter {
  std::string path;
  double value = 0.0;
  std::string unit;
};

// 지금 월드에서 바꿀 수 있는 값 전부 (화면의 "찾을 값" 표)
[[nodiscard]] std::vector<Parameter> list_parameters(srf_simulator::Physics& physics);
// 모르는 경로 · 못 쓰는 값이면 std::invalid_argument
[[nodiscard]] double get_parameter(srf_simulator::Physics& physics, const std::string& path);
void set_parameter(srf_simulator::Physics& physics, const std::string& path, double value);

struct Change {
  std::string path;
  double before = 0.0, after = 0.0;
};
struct Report {
  bool applied = false;         // false 면 아무것도 바뀌지 않았다
  std::string error;            // applied == false 인 까닭
  std::vector<Change> changes;  // 되돌릴 때 쓴다
  std::vector<std::string> notes;  // 건너뛴 값과 까닭 · 처음 값이 다른 경우
};

// physforge.parameters 결과를 넣는다. 시뮬레이션 스레드에서 부른다 (월드가 도는 중이면 step 사이).
//   accepted 가 아니면 넣지 않는다. 하나라도 못 넣으면 모두 되돌린다. 관절 자세 · 속도는 그대로 이어진다.
Report apply(srf_simulator::Physics& physics, const srf_engine::Json& parameters);
Report apply_file(srf_simulator::Physics& physics, const std::string& path);
// apply 가 바꾼 값을 되돌린다
void revert(srf_simulator::Physics& physics, const Report& report);

}  // namespace physforge_srf
