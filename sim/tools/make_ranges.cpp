// fts_make_ranges: measures the target range table of the temporary guidance (design 6.1,
// plan Task 5) and writes sim/src/ranges_table.inc. Built only with FTS_BUILD_APP.
//
// Usage: fts_make_ranges <commit> [output .inc] [data dir]
//   commit: the commit whose guidance and launch-azimuth speed are measured (written to the
//           table's provenance comment); output and data dir default to the source tree.
//
// For each grid payload the default flight (MissionInputs defaults: 35.0 deg N, 127.0 deg E,
// 21 March, local solar time 12:00, inclination 51.6 deg) is flown in 6DOF with the
// provisional configuration until the last stage ignites: a guidance hook records the state
// on its first call (the ignition frame) and ends the flight. The ascent up to that point
// does not depend on the target (fixed kick angle; the launch azimuth uses only the
// inclination and the provisional azimuth speed), so one flight serves both target kinds.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#include "flight.hpp"
#include "fts/constants.hpp"
#include "fts/elements.hpp"
#include "fts/sim/provisional.hpp"
#include "range_math.hpp"

using namespace fts;
using namespace fts::sim;

namespace {

constexpr double kReq = range_math::kEquatorialRadius;
constexpr double kLowerMargin = 20e3;           // m above the apogee at last-stage ignition
constexpr double kBudgetFraction = 0.9;         // of the last stage's dv_avail
constexpr double kCircularCap = 50000e3;        // m, search limits
constexpr double kApogeeCap = 100000e3;         // m

struct GridPoint {
  RocketId rocket;
  double payload_kg;
};

struct Ignition {
  bool captured = false;
  double t = 0, mass = 0, prop = 0;
  Vec3 r, v;
  bool fairing = false;  // still attached at ignition (counted in the mass)
};

Ignition fly_to_last_stage(const MissionInputs& in, const std::string& gravity_file) {
  const d3::World world(world_config(in, gravity_file));
  d3::FlightConfig cfg = provisional_flight_config(in, world);
  cfg.log_dt = 0;  // no time history
  Ignition ig;
  cfg.upper_guidance = [&ig](const d3::UpperStageInputs& s) {
    if (!ig.captured) {
      ig.captured = true;
      ig.t = s.t;
      ig.r = s.r;
      ig.v = s.v;
      ig.mass = s.mass;
      ig.prop = s.prop_left;
    }
    d3::UpperStageDecision d;
    d.engine_on = false;
    d.finished = true;
    return d;
  };
  d3::Flight flight(cfg, world);
  flight.run();
  ig.fairing = flight.configuration().fairing;
  return ig;
}

struct Row {
  GridPoint p;
  Ignition ig;
  double dv_avail = 0;
  double alt_min = 0, alt_max = 0, apo_min = 0, apo_max = 0;  // km
  double h_dv_min = 0;  // km, smallest affordable circular altitude (diagnostic)
};

std::string with_commas(double x, int decimals = 0) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.*f", decimals, std::fabs(x));
  std::string s = buf;
  const size_t dot = s.find('.');
  size_t end = dot == std::string::npos ? s.size() : dot;
  for (size_t i = end; i > 3; i -= 3) s.insert(i - 3, ",");
  return (x < 0 ? "-" : "") + s;
}

std::string today_utc() {
  const auto days = std::chrono::floor<std::chrono::days>(std::chrono::system_clock::now());
  const std::chrono::year_month_day ymd{days};
  char buf[32];
  std::snprintf(buf, sizeof buf, "%04d-%02u-%02u", static_cast<int>(ymd.year()), static_cast<unsigned>(ymd.month()),
                static_cast<unsigned>(ymd.day()));
  return buf;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s <commit> [output .inc] [data dir]\n", argv[0]);
    return 2;
  }
  const std::string commit = argv[1];
  const std::string out_path = argc > 2 ? argv[2] : FTS_SOURCE_DIR "/sim/src/ranges_table.inc";
  const std::string data_dir = argc > 3 ? argv[3] : FTS_DATA_DIR;
  const std::string gravity_file = data_dir + "/gravity/EGM2008_120.gfc";

  std::vector<GridPoint> grid;
  for (int k = 1; k <= 6; ++k) grid.push_back({RocketId::A, 100.0 * k});
  for (int k = 1; k <= 6; ++k) grid.push_back({RocketId::B, 1000.0 * k});

  const MissionInputs defaults;
  std::vector<Row> rows;
  try {
    for (const GridPoint& p : grid) {
      MissionInputs in;
      in.rocket = p.rocket;
      in.payload_kg = p.payload_kg;
      const auto t0 = std::chrono::steady_clock::now();
      Row row{p, fly_to_last_stage(in, gravity_file)};
      const double cpu = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
      const Ignition& ig = row.ig;
      if (!ig.captured) {
        std::fprintf(stderr, "%s %.0f kg: the last stage did not ignite\n", p.rocket == RocketId::A ? "A" : "B",
                     p.payload_kg);
        return 1;
      }
      const d3::StageSpec last = (p.rocket == RocketId::A ? d3::rocket_a() : d3::rocket_b()).stages.back();
      row.dv_avail = last.isp_vac * c::G0 * std::log(ig.mass / (ig.mass - ig.prop));
      const double budget = kBudgetFraction * row.dv_avail;
      const double apo0 = range_math::apogee_radius(ig.r, ig.v) - kReq;
      row.alt_min = row.apo_min = (apo0 + kLowerMargin) / 1e3;
      row.alt_max = range_math::max_circular_altitude(ig.r, ig.v, budget, kCircularCap) / 1e3;
      row.apo_max = range_math::max_apogee_altitude(ig.r, ig.v, budget, kApogeeCap) / 1e3;
      row.h_dv_min = range_math::min_circular_altitude(ig.r, ig.v, budget, kCircularCap) / 1e3;
      if (!std::isfinite(row.alt_max) || !std::isfinite(row.apo_max)) {
        std::fprintf(stderr, "%s %.0f kg: no affordable target (circular %.1f, apogee %.1f km)\n",
                     p.rocket == RocketId::A ? "A" : "B", p.payload_kg, row.alt_max, row.apo_max);
        return 1;
      }
      const Elements el = rv_to_elements({ig.r, ig.v}, c::GM_EARTH);
      std::printf(
          "%s %5.0f kg: ignition t %.1f s, alt %.1f km, speed %.1f m/s, gamma %.2f deg, i %.3f deg, apogee %.1f km, "
          "m0 %.1f kg (fairing %s), prop %.1f kg, dv_avail %.1f m/s -> circular %.1f..%.1f km (dv-feasible from "
          "%.1f), apogee %.1f..%.1f km [%.1f s]\n",
          p.rocket == RocketId::A ? "A" : "B", p.payload_kg, ig.t, (norm(ig.r) - kReq) / 1e3, norm(ig.v),
          std::asin(dot(ig.r, ig.v) / (norm(ig.r) * norm(ig.v))) / c::DEG, el.i / c::DEG, apo0 / 1e3, ig.mass,
          ig.fairing ? "on" : "off", ig.prop, row.dv_avail, row.alt_min, row.alt_max, row.h_dv_min, row.apo_min,
          row.apo_max, cpu);
      std::fflush(stdout);
      rows.push_back(row);
    }
  } catch (const std::exception& e) {
    std::fprintf(stderr, "error: %s\n", e.what());
    return 1;
  }

  std::FILE* f = std::fopen(out_path.c_str(), "w");
  if (!f) {
    std::fprintf(stderr, "cannot write %s\n", out_path.c_str());
    return 1;
  }
  std::fprintf(f,
               "// Target range table of the temporary guidance (design 6.1, plan Task 5).\n"
               "// GENERATED by fts_make_ranges (sim/tools/make_ranges.cpp); do not edit by hand.\n"
               "//\n"
               "// Provenance\n"
               "//   measured %s (UTC) on commit %s: its temporary guidance (sim/src/temp_guidance.cpp) and\n"
               "//   launch-azimuth speed (A 2,013.6 / B 2,230.9 m/s, sim/src/provisional.cpp); provisional\n"
               "//   control values from D3 commit af8f9f1 (plan Global Constraints). No disturbances.\n"
               "//   Default launch conditions: %.1f deg N, %.1f deg E, %d/%d (month/day), local solar time\n"
               "//   %.2f h, target inclination %.1f deg, F10.7 %.0f..%.0f, Ap %.0f. Other sites and\n"
               "//   inclinations: the ranges are approximate (design 6.1).\n"
               "// Method: one 6DOF flight per grid payload up to the last stage's first ignition; from that\n"
               "//   state (r0, v0, stack mass m0) and dv_avail = Isp_vac g0 ln(m0 / (m0 - m_prop_last)), with an\n"
               "//   impulsive two-body model (sim/tools/range_math.hpp):\n"
               "//   - alt_min = apo_min = two-body apogee altitude at ignition + %.0f km;\n"
               "//   - alt_max: largest h with dv1(h) + dv2(h) <= %.1f dv_avail (scan + bisection, cap %s km);\n"
               "//   - apo_max: largest h_a with dv1(h_a) <= %.1f dv_avail (bisection, cap %s km);\n"
               "//   - dv1(h): speed change along v0 (flight-path angle kept) that puts the apogee at\n"
               "//     6,378,137 m + h (bisection on the speed); dv2(h): from that apogee speed to the\n"
               "//     circular speed there. Between grid payloads the ranges are interpolated linearly.\n"
               "//   m0 includes the fairing when it is still attached at ignition (column comment).\n"
               "// Columns: rocket, payload [kg], alt_min, alt_max, apo_min, apo_max [km]\n",
               today_utc().c_str(), commit.c_str(), defaults.site_lat_deg, defaults.site_lon_deg, defaults.month,
               defaults.day, defaults.local_solar_hour, defaults.incl_deg, defaults.solar.f_min, defaults.solar.f_max,
               defaults.solar.ap, kLowerMargin / 1e3, kBudgetFraction, with_commas(kCircularCap / 1e3).c_str(),
               kBudgetFraction, with_commas(kApogeeCap / 1e3).c_str());
  for (const Row& r : rows) {
    const Ignition& ig = r.ig;
    std::fprintf(f,
                 "{RocketId::%s, %.0f, %.1f, %.1f, %.1f, %.1f},  // ignition t %.1f s, %.1f km, %s m/s, gamma %.2f deg; "
                 "m0 %s kg (fairing %s), prop %s kg, dv_avail %s m/s; affordable circular from %.1f km\n",
                 r.p.rocket == RocketId::A ? "A" : "B", r.p.payload_kg, r.alt_min, r.alt_max, r.apo_min, r.apo_max,
                 ig.t, (norm(ig.r) - kReq) / 1e3, with_commas(norm(ig.v), 1).c_str(),
                 std::asin(dot(ig.r, ig.v) / (norm(ig.r) * norm(ig.v))) / c::DEG, with_commas(ig.mass, 1).c_str(),
                 ig.fairing ? "on" : "off", with_commas(ig.prop, 1).c_str(), with_commas(r.dv_avail, 1).c_str(),
                 r.h_dv_min);
  }
  std::fclose(f);
  std::printf("wrote %s\n", out_path.c_str());
  return 0;
}
