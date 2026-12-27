#include "physforge_web_plugin.hpp"

#include <algorithm>
#include <functional>
#include <stdexcept>
#include <utility>

#include <srf_engine/context.hpp>
#include <srf_engine/msgs.hpp>
#include <srf_engine/net/origin.hpp>
#include <srf_viz/web/web_rpc.hpp>

namespace physforge_srf::viz {
namespace {

using srf_engine::Json;
using srf_viz::web::WebRpc;

// 로봇 쪽 서비스 (sim_tuning.hpp · recorder.hpp). 이 웹 서버는 물리 엔진 없이 빌드하므로 이름만 안다
Json ask(srf_engine::Context& context, const std::string& app, const char* service, const Json& request) {
  using srf_engine::msgs::String;
  const std::string text = context.services().call<String, String>(service, String{request.dump()}, app.empty() ? srf_engine::net::AppFilter{} : srf_engine::net::parse_app(app)).data;
  auto reply = Json::parse(text);
  if (!reply) throw std::runtime_error("알 수 없는 답이다");
  return *reply;
}

class PhysForgeWebPlugin final : public srf_viz::web::VizWebPlugin {
 public:
  explicit PhysForgeWebPlugin(WorkbenchOptions options)
      : VizWebPlugin({"physforge", "Sim2Real", "/plugins/physforge.js"}), bench_(std::make_shared<Workbench>(std::move(options))) {}

  void configure(srf_viz::web::VizWebHost& host) override {
    host.add_www(PHYSFORGE_SRF_DIR "/viz/web/www");
    WebRpc& rpc = host.rpc();
    srf_engine::Context& context = host.context();
    const auto add = [&rpc](const std::string& name, std::function<Json(const Json&)> work) {
      rpc.add("physforge/" + name, [work = std::move(work)](const Json& params, const WebRpc::Notify&) { return work(params); });
    };
    add("state", [bench = bench_](const Json&) { return bench->state(); });
    add("start", [bench = bench_](const Json& p) { return bench->start(p); });
    add("stop", [bench = bench_](const Json&) { return bench->stop(), Json::object(); });
    add("progress", [bench = bench_](const Json& p) { return bench->progress(static_cast<std::size_t>(std::max<std::int64_t>(0, p["since"].as_int()))); });
    add("result", [bench = bench_](const Json& p) { return bench->result(p["name"].as_string()); });
    add("curve", [bench = bench_](const Json& p) { return bench->curve(p["name"].as_string(), p["segment"].as_string(), p["column"].as_string()); });
    // 고른 로봇 (app) 에게: {"app": "이름#id", "op": …}
    add("sim", [&context](const Json& p) { return ask(context, p["app"].as_string(), "physforge/sim", p); });
    add("record", [&context](const Json& p) { return ask(context, p["app"].as_string(), "physforge/record", p); });
    add("apply", [&context, bench = bench_](const Json& p) {
      const std::string name = p["name"].as_string();
      Json request = Json::object(), parameters = Json::object();
      const Json all = bench->result(name);
      for (const char* key : {"format", "accepted", "parameters"}) parameters[key] = all[key];
      request["op"] = "apply", request["source"] = name, request["parameters"] = std::move(parameters);
      return ask(context, p["app"].as_string(), "physforge/sim", request);
    });
    add("fetch", [&context, bench = bench_](const Json& p) {
      bench->fetch(p["name"].as_string(), [&context, app = p["app"].as_string()](const Json& request) { return ask(context, app, "physforge/record", request); });
      return Json::object();
    });
  }

 private:
  std::shared_ptr<Workbench> bench_;
};

}  // namespace

void register_web_plugin(srf_viz::web::VizWebPluginRegistry& registry, WorkbenchOptions options) {
  registry.add("physforge", [options = std::move(options)] { return std::make_unique<PhysForgeWebPlugin>(options); });
}

}  // namespace physforge_srf::viz
