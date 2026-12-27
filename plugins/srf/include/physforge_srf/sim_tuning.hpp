#pragma once

// 켜진 시뮬레이터에 PhysForge 가 찾은 값을 넣고 되돌리는 시뮬 플러그인. 화면 (viz/web) 이 이 로봇의 App 에 있는 서비스 하나를 부른다.
//
//   physforge_srf::SimTuning tuning({.file = context.artifacts_directory() + "/physforge.json"});
//   simulator.add_plugin(tuning, slot);        // tuning 은 simulator 보다 오래 살아야 한다
//
// 서비스 "physforge/sim" (msgs::String → msgs::String, 안은 JSON)
//   {"op": "state"}                                              넣어 둔 값의 이력
//   {"op": "values"}                                             바꿀 수 있는 값 전부와 지금 값
//   {"op": "apply", "source": "<결과 이름>", "parameters": {…}}   physforge.parameters 를 넣는다 (채택된 결과의 apply 인 값만)
//   {"op": "revert"}                                             맨 나중에 넣은 것을 되돌린다
//   답: {"ok", "error", "notes": […], "applied": [{"source", "changes": [{"path", "before", "after"}]}], "values": […]}
// 값의 이름은 로봇 하나짜리 월드의 이름이다 (joint.wheel_left_joint.damping). 여러 대면 prefix 가 이 로봇 것으로 바꾼다. world.* 는 모두가 함께 쓴다.

#include <memory>
#include <string>

#include <srf_engine/service.hpp>
#include <srf_simulator/sim_plugin.hpp>

namespace physforge_srf {

inline constexpr const char* kSimService = "physforge/sim";

struct SimTuningOptions {
  std::string file;    // 넣은 값을 적어 두는 파일: 다음에 켤 때 다시 넣는다. 비우면 켜져 있는 동안만
  std::string prefix;  // 한 월드의 둘째 로봇부터 MuJoCo 이름에 붙는 앞머리 ("r2_", "r3_" … 월드에 넣은 차례)
};

class SimTuning final : public srf_simulator::SimPlugin {
 public:
  explicit SimTuning(SimTuningOptions options = {});
  ~SimTuning() override;
  void initialize(srf_simulator::SimHost& host, srf_simulator::RobotSlot& robot) override;
  void shutdown() override;

 private:
  struct State;
  std::shared_ptr<State> state_;
  srf_engine::ServiceServer service_;
};

}  // namespace physforge_srf
