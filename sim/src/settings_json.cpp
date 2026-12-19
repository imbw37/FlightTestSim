#include "fts/sim/settings_json.hpp"

#include <set>
#include <utility>
#include <vector>

#include <nlohmann/json.hpp>

#include "fts/sim/input_check.hpp"

namespace fts::sim {

namespace {

using nlohmann::json;

// One table of the file's keys, used by both directions: a key, a pointer to the field.
struct Fields {
  std::vector<std::pair<const char*, double*>> numbers;
  std::vector<std::pair<const char*, int*>> integers;
  std::vector<std::pair<const char*, bool*>> flags;
};

Fields fields(MissionInputs& in) {
  Fields f;
  f.numbers = {{"sat_perigee_km", &in.sat.perigee_km},
               {"sat_apogee_km", &in.sat.apogee_km},
               {"sat_incl_deg", &in.sat.incl_deg},
               {"sat_raan_deg", &in.sat.raan_deg},
               {"sat_argp_deg", &in.sat.argp_deg},
               {"sat_mean_anomaly_deg", &in.sat.mean_anomaly_deg},
               {"payload_kg", &in.payload_kg},
               {"site_lat_deg", &in.site_lat_deg},
               {"site_lon_deg", &in.site_lon_deg},
               {"local_solar_hour", &in.local_solar_hour},
               {"alt_km", &in.alt_km},
               {"perigee_km", &in.perigee_km},
               {"apogee_km", &in.apogee_km},
               {"incl_deg", &in.incl_deg},
               {"drag_bc_m2_per_kg", &in.drag_bc},
               {"srp_bc_m2_per_kg", &in.srp_bc},
               {"f107_min", &in.solar.f_min},
               {"f107_max", &in.solar.f_max},
               {"solar_phase0", &in.solar.phase0},
               {"ap", &in.solar.ap},
               {"orbit_days", &in.orbit_days},
               {"misalign_deg", &in.dist.misalign_deg},
               {"misalign_az_deg", &in.dist.misalign_az_deg},
               {"sep_pitch_dps", &in.dist.sep_pitch_dps},
               {"sep_yaw_dps", &in.dist.sep_yaw_dps},
               {"gust_size_m", &in.dist.gust_size_m},
               {"gust_base_km", &in.dist.gust_base_km},
               {"gust_dir_deg", &in.dist.gust_dir_deg}};
  f.integers = {{"month", &in.month}, {"day", &in.day}};
  f.flags = {{"misalign_on", &in.dist.misalign_on}, {"sep_rate_on", &in.dist.sep_rate_on}};
  return f;
}

// The enumerations: a key and its names, in the order of the enum's values.
template <class E>
struct Names {
  const char* key;
  E* field;
  std::vector<std::pair<E, const char*>> names;
};

struct Enums {
  Names<MissionMode> mode;
  Names<RocketId> rocket;
  Names<TargetKind> kind;
  Names<LaunchSolution> launch;
  Names<GustModel> gust;
};

Enums enums(MissionInputs& in) {
  return {{"mode", &in.mode, {{MissionMode::Launch, "launch"}, {MissionMode::SatelliteOnly, "satellite"}}},
          {"rocket", &in.rocket, {{RocketId::A, "A"}, {RocketId::B, "B"}}},
          {"target_kind", &in.kind, {{TargetKind::Circular, "circular"}, {TargetKind::Elliptical, "elliptical"}}},
          {"launch_direction", &in.launch, {{LaunchSolution::North, "north"}, {LaunchSolution::South, "south"}}},
          {"gust_model",
           &in.dist.gust,
           {{GustModel::None, "none"}, {GustModel::Classical, "classical"}, {GustModel::Model1997, "model1997"}}}};
}

template <class F>
void each_enum(Enums& e, F&& f) {
  f(e.mode);
  f(e.rocket);
  f(e.kind);
  f(e.launch);
  f(e.gust);
}

std::string item(const char* key, const std::string& what) { return std::string("설정 파일의 항목 ") + key + ": " + what; }

}  // namespace

std::string settings_to_json(const MissionInputs& in) {
  MissionInputs copy = in;
  json j;
  j["format"] = kSettingsFormat;
  Enums e = enums(copy);
  each_enum(e, [&](auto& n) {
    for (const auto& [value, name] : n.names)
      if (*n.field == value) j[n.key] = name;
  });
  const Fields f = fields(copy);
  for (const auto& [key, p] : f.numbers) j[key] = *p;  // shortest text that reads back to the same bits
  for (const auto& [key, p] : f.integers) j[key] = *p;
  for (const auto& [key, p] : f.flags) j[key] = *p;
  return j.dump(2);
}

std::optional<MissionInputs> settings_from_json(const std::string& text, std::string* error_ko) {
  auto fail = [&](const std::string& why) -> std::optional<MissionInputs> {
    if (error_ko) *error_ko = why;
    return std::nullopt;
  };
  const json j = json::parse(text, nullptr, false);
  if (j.is_discarded()) return fail("설정 파일을 읽지 못했습니다: JSON 형식이 아닙니다.");
  if (!j.is_object()) return fail("설정 파일을 읽지 못했습니다: JSON 객체가 아닙니다.");
  const auto format = j.find("format");
  if (format == j.end()) return fail("설정 파일에 빠진 항목이 있습니다: format");
  if (!format->is_number_integer() || format->get<long long>() != kSettingsFormat)
    return fail("설정 파일의 형식 번호(" + format->dump() + ")를 모릅니다. 이 프로그램은 형식 " +
                std::to_string(kSettingsFormat) + "을 읽습니다.");

  MissionInputs in;
  const Fields f = fields(in);
  Enums e = enums(in);
  std::set<std::string> known{"format"};
  for (const auto& [key, p] : f.numbers) known.insert(key);
  for (const auto& [key, p] : f.integers) known.insert(key);
  for (const auto& [key, p] : f.flags) known.insert(key);
  each_enum(e, [&](auto& n) { known.insert(n.key); });
  for (const auto& [key, value] : j.items())
    if (!known.count(key)) return fail("설정 파일에 모르는 항목이 있습니다: " + key);

  std::string why;
  auto get = [&](const char* key) -> const json* {
    const auto it = j.find(key);
    if (it == j.end()) {
      if (why.empty()) why = std::string("설정 파일에 빠진 항목이 있습니다: ") + key;
      return nullptr;
    }
    return &*it;
  };
  each_enum(e, [&](auto& n) {
    const json* v = get(n.key);
    if (!v || !why.empty()) return;
    if (!v->is_string()) {
      why = item(n.key, "문자열이어야 합니다.");
      return;
    }
    const std::string s = v->template get<std::string>();
    for (const auto& [value, name] : n.names)
      if (s == name) {
        *n.field = value;
        return;
      }
    why = item(n.key, "모르는 값 \"" + s + "\"입니다.");
  });
  for (const auto& [key, p] : f.numbers) {
    const json* v = why.empty() ? get(key) : nullptr;
    if (!v) continue;
    if (!v->is_number()) why = item(key, "숫자여야 합니다.");
    else *p = v->get<double>();
  }
  for (const auto& [key, p] : f.integers) {
    const json* v = why.empty() ? get(key) : nullptr;
    if (!v) continue;
    if (!v->is_number_integer()) why = item(key, "정수여야 합니다.");
    else *p = v->get<int>();
  }
  for (const auto& [key, p] : f.flags) {
    const json* v = why.empty() ? get(key) : nullptr;
    if (!v) continue;
    if (!v->is_boolean()) why = item(key, "true나 false여야 합니다.");
    else *p = v->get<bool>();
  }
  if (!why.empty()) return fail(why);
  if (const std::string bad = validate_inputs(in); !bad.empty())
    return fail("불러온 설정으로는 계산을 시작할 수 없습니다: " + bad);
  if (error_ko) error_ko->clear();
  return in;
}

}  // namespace fts::sim
