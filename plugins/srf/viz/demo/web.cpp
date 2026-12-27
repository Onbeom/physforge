// Sim2Real 탭만 단 웹 뷰어 (조종 · 진단 탭과 함께). 앱의 웹 main 에 한 줄로 다는 본보기이기도 하다
//   sim2real_web --robot 127.0.0.1:9000 --port 8080      → 브라우저에서 http://localhost:8080
#include <cstdio>
#include <string>

#include <srf_engine/app.hpp>
#include <srf_viz/web/viz_web.hpp>
#include <srf_viz/web/viz_web_cli.hpp>
#include <srf_viz/web/viz_web_plugins.hpp>

#include "physforge_web_plugin.hpp"

int main(int argc, char** argv) {
  srf_viz::web::VizWebOptions options;
  bool help = false;
  std::string error;
  if (!srf_viz::web::parse_viz_web_options(argc, argv, options, help, error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }
  if (help) return 0;
  srf_viz::web::VizWebPluginRegistry registry;
  srf_viz::web::register_web_plugins(registry, {"teleop"});
  physforge_srf::viz::register_web_plugin(registry);  // ← 이 한 줄
  srf_viz::web::register_web_plugins(registry, {"diagnostics"});
  options.forward_topics = {{"scan", srf_engine::net::Kind::Scan, srf_engine::QOS_SENSOR_DATA}};

  srf_engine::Context::Options app_options;
  app_options.network.receive_from_known_apps = true;
  app_options.network.name = "viz";
  app_options.network.add_server(options.robot_host, options.robot_port, options.token);
  srf_engine::App app(nullptr, app_options);
  srf_viz::web::VizWeb web(std::move(options), std::move(registry), app.context());
  if (!web.initialize(error)) {
    std::fprintf(stderr, "%s\n", error.c_str());
    return 1;
  }
  return web.run();
}
