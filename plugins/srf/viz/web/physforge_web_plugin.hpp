#pragma once

#include <memory>

#include <srf_viz/web/viz_web_plugins.hpp>

#include "workbench.hpp"

namespace physforge_srf::viz {

// 웹 화면의 Sim2Real 탭: 기록을 고르고 → PhysForge 로 값을 찾고 → 켜진 시뮬에 넣는다.
//   앱의 웹 main 에서: physforge_srf::viz::register_web_plugin(registry);
//   로봇 · 시뮬 쪽에는 녹화 스위치 (recorder.hpp 의 RecordingService) 와 값을 넣는 곳 (sim_tuning.hpp 의 SimTuning) 을 단다. 없으면 그 단추만 쉰다
void register_web_plugin(srf_viz::web::VizWebPluginRegistry& registry, WorkbenchOptions options = {});

}  // namespace physforge_srf::viz
