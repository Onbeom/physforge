#pragma once

// PhysForge 측정 파일 (physforge.measurement) 읽기. srf_forward 와 srf_rehearse 가 함께 쓴다

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <srf_engine/util/json.hpp>

namespace physforge_srf {

constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

struct Column {
  std::string key, quantity, target, axis;
  std::vector<double> t, v;  // 빈 칸은 뺀 것
};

inline std::vector<Column> read_series(const std::filesystem::path& folder, const srf_engine::Json& series) {
  const std::filesystem::path file = folder / series["file"].as_string();
  std::ifstream in(file);
  std::string line, cell;
  if (!std::getline(in, line)) throw std::runtime_error("읽지 못했다: " + file.string());
  std::vector<std::string> header;
  for (std::istringstream s(line); std::getline(s, cell, ',');) header.push_back(cell.substr(0, cell.find('\r')));
  const auto time = std::find(header.begin(), header.end(), series["time"].as_string("t")) - header.begin();
  if (time == static_cast<std::ptrdiff_t>(header.size())) throw std::runtime_error("시각 열이 없다: " + file.string());
  std::vector<Column> columns(header.size());
  for (std::size_t i = 0; i < header.size(); ++i) {
    const srf_engine::Json& c = series["columns"][header[i]];
    columns[i] = {header[i], c["quantity"].as_string(), c["target"].as_string(), c["axis"].as_string(), {}, {}};
  }
  while (std::getline(in, line)) {
    std::vector<double> row;
    for (std::istringstream s(line); std::getline(s, cell, ',');) {
      char* end = nullptr;
      const double v = std::strtod(cell.c_str(), &end);
      row.push_back(end == cell.c_str() ? kNan : v);
    }
    if (static_cast<std::size_t>(time) >= row.size() || !std::isfinite(row[time])) continue;
    for (std::size_t i = 0; i < std::min(row.size(), columns.size()); ++i) {
      if (columns[i].quantity.empty() || !std::isfinite(row[i])) continue;
      columns[i].t.push_back(row[time]);
      columns[i].v.push_back(row[i]);
    }
  }
  std::erase_if(columns, [](const Column& c) { return c.quantity.empty(); });
  for (const Column& c : columns)
    if (!std::is_sorted(c.t.begin(), c.t.end())) throw std::runtime_error("시각이 거꾸로 간다: " + file.string());
  return columns;
}

// t 에 살아 있는 명령 (마지막으로 받은 값). 아직 없으면 NaN
inline double held(const Column& c, double t) {
  const auto it = std::upper_bound(c.t.begin(), c.t.end(), t);
  return it == c.t.begin() ? kNan : c.v[static_cast<std::size_t>(it - c.t.begin()) - 1];
}

inline srf_engine::Json read_measurement(const std::string& file) {
  std::ifstream in(file);
  std::stringstream buffer;
  buffer << in.rdbuf();
  auto json = in ? srf_engine::Json::parse(buffer.str()) : std::nullopt;
  if (!json || (*json)["format"].as_string() != "physforge.measurement") throw std::runtime_error("physforge.measurement 파일이 아니다: " + file);
  return std::move(*json);
}

}  // namespace physforge_srf
