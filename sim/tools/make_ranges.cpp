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
// The rules applied to that state are written into the table's comment (see header()).
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <exception>
#include <fstream>
#include <stdexcept>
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
constexpr double kLowerMargin = 20e3;        // m above the apogee at last-stage ignition (plan)
constexpr double kBudgetFraction = 0.95;     // of the last stage's dv_avail (plan: 0.9, see header)
constexpr double kSeparationLimit = 2700.0;  // s since lift-off: d3 FlightConfig::t_max 3,000 s - 10 %
constexpr double kMinPerigee = 150e3;        // m, elliptical cutoff perigee (the inputs' perigee floor)
constexpr double kCircularCap = 50000e3;     // m, search limits
constexpr double kApogeeCap = 100000e3;      // m

struct GridPoint {
  RocketId rocket;
  double payload_kg;
};

struct Ignition {
  bool captured = false;
  double t = 0, mass = 0, prop = 0;
  Vec3 r, v;
  bool fairing = false;  // still attached at ignition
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
  double m0 = 0;        // kg, ignition mass without a still-attached fairing
  double dv_avail = 0;  // m/s
  double dv_with_fairing = 0;
  double apo0 = 0;                                            // km, apogee at ignition
  double alt_min = 0, alt_max = 0, apo_min = 0, apo_max = 0;  // km, table values
  double alt_max_fuel = 0, alt_max_time = 0, apo_min_perigee = 0;  // km, the limits behind them (NaN: none)
  double apo_max_impulsive = 0;  // km, plan Task 5's rule (diagnostic)
};

std::string with_commas(double x, int decimals = 0) {
  if (!std::isfinite(x)) return std::isnan(x) ? "none" : "inf";
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.*f", decimals, std::fabs(x));
  std::string s = buf;
  const size_t dot = s.find('.');
  const size_t end = dot == std::string::npos ? s.size() : dot;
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

const char* name(RocketId r) { return r == RocketId::A ? "A" : "B"; }

// printf-style formatting into a string (the table is written with std::ofstream).
#if defined(__GNUC__)
__attribute__((format(printf, 1, 2)))
#endif
std::string sformat(const char* fmt, ...) {
  va_list ap, ap2;
  va_start(ap, fmt);
  va_copy(ap2, ap);
  const int n = std::vsnprintf(nullptr, 0, fmt, ap);
  va_end(ap);
  std::vector<char> buf(static_cast<size_t>(n > 0 ? n : 0) + 1);
  std::vsnprintf(buf.data(), buf.size(), fmt, ap2);
  va_end(ap2);
  return buf.data();
}

Row measure(const GridPoint& p, const std::string& gravity_file) {
  MissionInputs in;
  in.rocket = p.rocket;
  in.payload_kg = p.payload_kg;
  Row row{p, fly_to_last_stage(in, gravity_file)};
  const Ignition& ig = row.ig;
  if (!ig.captured) throw std::runtime_error("the last stage did not ignite");
  const d3::VehicleSpec vehicle = p.rocket == RocketId::A ? d3::rocket_a() : d3::rocket_b();
  const d3::StageSpec& last = vehicle.stages.back();
  const range_math::Engine eng{last.thrust_vac, last.isp_vac * c::G0};
  row.m0 = ig.mass - (ig.fairing ? vehicle.fairing_mass : 0.0);
  const double m_dry = row.m0 - ig.prop;
  row.dv_avail = eng.ve * std::log(row.m0 / m_dry);
  row.dv_with_fairing = eng.ve * std::log(ig.mass / (ig.mass - ig.prop));
  const double budget = kBudgetFraction * row.dv_avail;
  const double apo0 = range_math::apogee_radius(ig.r, ig.v) - kReq;
  row.apo0 = apo0 / 1e3;

  // circular: fuel and separation-time limits
  const std::vector<range_math::BurnSample> burn =
      range_math::first_burn(ig.r, ig.v, row.m0, m_dry, eng, kReq + kApogeeCap);
  row.alt_max_fuel = range_math::max_circular_altitude(ig.r, ig.v, budget, kCircularCap) / 1e3;
  row.alt_max_time = range_math::max_circular_altitude_by_time(burn, ig.t, eng, kSeparationLimit) / 1e3;
  row.alt_min = (apo0 + kLowerMargin) / 1e3;
  // No circular target when either limit has none (NaN): alt_max = the apogee at ignition,
  // below alt_min. Explicit: std::min drops a NaN in its second argument.
  if (std::isnan(row.alt_max_fuel) || std::isnan(row.alt_max_time)) row.alt_max = row.apo0;
  else row.alt_max = std::min(row.alt_max_fuel, row.alt_max_time);

  // elliptical: fuel limit (finite burn) and the cutoff perigee
  row.apo_max = std::min(range_math::max_apogee_by_fuel(burn, row.m0, eng, budget), kApogeeCap) / 1e3;
  row.apo_max_impulsive = range_math::max_apogee_altitude(ig.r, ig.v, budget, kApogeeCap) / 1e3;
  row.apo_min_perigee = range_math::min_apogee_for_perigee(burn, kReq + kMinPerigee) / 1e3;
  // perigee never reaches 150 km: no elliptical target, apo_min = apo_max + 1 km (empty)
  const double perigee_bound = std::isnan(row.apo_min_perigee) ? row.apo_max + 1.0 : row.apo_min_perigee;
  row.apo_min = std::max(row.alt_min, perigee_bound);
  return row;
}

std::string header(const std::string& commit) {
  const MissionInputs d;
  return sformat(
      "// Target range table of the temporary guidance (design 6.1, plan Task 5).\n"
      "// GENERATED by fts_make_ranges (sim/tools/make_ranges.cpp); do not edit by hand.\n"
      "//\n"
      "// Provenance\n"
      "//   Measured %s (UTC) on commit %s: its temporary guidance (sim/src/temp_guidance.cpp) and\n"
      "//   launch-azimuth speed (A 2,013.6 / B 2,230.9 m/s, sim/src/provisional.cpp); provisional\n"
      "//   control values from D3 commit af8f9f1 (plan Global Constraints). No disturbances.\n"
      "//   Default launch conditions: %.1f deg N, %.1f deg E, %d/%d (month/day), local solar time\n"
      "//   %.2f h, target inclination %.1f deg, F10.7 %.0f..%.0f, Ap %.0f. At other sites and\n"
      "//   inclinations the ranges are approximate (design 6.1).\n"
      "// Method\n"
      "//   One 6DOF flight per grid payload up to the last stage's first ignition, giving (r0, v0)\n"
      "//   and the stack mass. m0 = that mass without the fairing when it is still attached (A: it\n"
      "//   separates 6.6 s into the burn; counting it understates dv_avail by ~530 m/s, 10 %%).\n"
      "//   dv_avail = Isp_vac g0 ln(m0 / (m0 - m_prop_last)). Models (sim/tools/range_math.hpp):\n"
      "//   - impulsive: dv1(h) = speed change along v0 (flight-path angle kept) putting the apogee at\n"
      "//     6,378,137 m + h (bisection on the speed); dv2(h) = from that apogee speed to the circular\n"
      "//     speed there;\n"
      "//   - finite first burn: point mass, thrust along v (the guidance's first burn), from the\n"
      "//     ignition state: separation time, cutoff perigee and the elliptical fuel use (6DOF\n"
      "//     checks: separation within 2 s, GTO perigee within 0.5 km, GTO propellant within 0.4 %%).\n"
      "// Margin rules\n"
      "//   alt_min = two-body apogee altitude at ignition + %.0f km.\n"
      "//   alt_max = min(largest h with dv1 + dv2 <= %.2f dv_avail (scan + bisection, cap %s km),\n"
      "//                 largest h whose predicted separation is <= %s s (d3 t_max 3,000 s)).\n"
      "//             No circular target: alt_max = the apogee at ignition (below alt_min).\n"
      "//   apo_min = max(alt_min, smallest apogee whose first-burn cutoff has perigee >= %.0f km).\n"
      "//             Never reached (the burn ends still climbing, e.g. A): apo_max + 1 km (empty).\n"
      "//   apo_max = the apogee where the finite first burn has spent %.2f dv_avail (cap %s km).\n"
      "// Plan Task 5 had 0.90, the impulsive dv1 for apo_max and no time or perigee rule:\n"
      "//   - with 0.90 the default A 300 kg / 500 km (0.904 dv_avail) is outside; 6DOF flights at\n"
      "//     the %.2f circular edges keep ~5.5 %% of dv_avail (A 300 kg 905 km: 57 kg left;\n"
      "//     B 5,000 kg 1,008 km: 224 kg left, separation 2,720 s);\n"
      "//   - the impulsive dv1 ignores the burn's gravity loss: 6DOF B 6,000 kg ran dry at 669 km\n"
      "//     for its impulsive limit of 848 km (row comment: impulsive value).\n"
      "//   Between grid payloads all four values are interpolated linearly; a range is empty when\n"
      "//   its minimum exceeds its maximum.\n"
      "// Columns: rocket, payload [kg], alt_min, alt_max, apo_min, apo_max [km]\n",
      today_utc().c_str(), commit.c_str(), d.site_lat_deg, d.site_lon_deg, d.month, d.day, d.local_solar_hour,
      d.incl_deg, d.solar.f_min, d.solar.f_max, d.solar.ap, kLowerMargin / 1e3, kBudgetFraction,
      with_commas(kCircularCap / 1e3).c_str(), with_commas(kSeparationLimit).c_str(), kMinPerigee / 1e3, kBudgetFraction,
      with_commas(kApogeeCap / 1e3).c_str(), kBudgetFraction);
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

  std::vector<Row> rows;
  for (const GridPoint& p : grid) {
    const auto t0 = std::chrono::steady_clock::now();
    try {
      rows.push_back(measure(p, gravity_file));
    } catch (const std::exception& e) {
      std::fprintf(stderr, "%s %.0f kg: %s\n", name(p.rocket), p.payload_kg, e.what());
      return 1;
    }
    const double cpu = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    const Row& r = rows.back();
    std::printf(
        "%s %5.0f kg: ignition t %.1f s, apogee %.1f km, m0 %.1f kg (fairing %s), dv_avail %.1f m/s (with fairing "
        "%.1f) -> circular %.1f..%.1f km (fuel %s, time %s), apogee %.1f..%.1f km (perigee rule %s, impulsive "
        "max %s) [%.1f s]\n",
        name(p.rocket), p.payload_kg, r.ig.t, r.apo0, r.m0, r.ig.fairing ? "on" : "off", r.dv_avail, r.dv_with_fairing,
        r.alt_min, r.alt_max, with_commas(r.alt_max_fuel, 1).c_str(), with_commas(r.alt_max_time, 1).c_str(), r.apo_min,
        r.apo_max, with_commas(r.apo_min_perigee, 1).c_str(), with_commas(r.apo_max_impulsive, 1).c_str(), cpu);
    std::fflush(stdout);
  }

  std::string text = header(commit);
  for (const Row& r : rows) {
    const Ignition& ig = r.ig;
    const Elements el = rv_to_elements({ig.r, ig.v}, c::GM_EARTH);
    text += sformat("{RocketId::%s, %.0f, %.1f, %.1f, %.1f, %.1f},  // ignition t %.1f s, %.1f km, %s m/s, gamma %.2f deg, "
                 "i %.2f deg, apogee %.1f km; m0 %s kg (fairing %s at ignition), dv_avail %s m/s; circular limits: "
                 "fuel %s, time %s km; elliptical perigee rule %s, impulsive apo_max %s km\n",
                 name(r.p.rocket), r.p.payload_kg, r.alt_min, r.alt_max, r.apo_min, r.apo_max, ig.t,
                 (norm(ig.r) - kReq) / 1e3, with_commas(norm(ig.v), 1).c_str(),
                 std::asin(dot(ig.r, ig.v) / (norm(ig.r) * norm(ig.v))) / c::DEG, el.i / c::DEG, r.apo0,
                 with_commas(r.m0, 1).c_str(), ig.fairing ? "on" : "off", with_commas(r.dv_avail, 1).c_str(),
                 with_commas(r.alt_max_fuel, 1).c_str(), with_commas(r.alt_max_time, 1).c_str(),
                 with_commas(r.apo_min_perigee, 1).c_str(), with_commas(r.apo_max_impulsive, 1).c_str());
  }
  std::ofstream out(out_path, std::ios::binary);  // LF line endings on every platform
  out << text;
  out.close();
  if (!out) {
    std::fprintf(stderr, "cannot write %s\n", out_path.c_str());
    return 1;
  }
  std::printf("wrote %s\n", out_path.c_str());
  return 0;
}
