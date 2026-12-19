#pragma once
// The values decided by the D3 experiment (decision 0006, RESULTS.md) and the flight
// configuration built from them. A library part of fts_d3_control so that the D4 guidance
// library and the product use the same configuration as the experiment programs
// (experiment.hpp includes this header).
#include <array>
#include <string>
#include <vector>

#include "flight.hpp"

namespace fts::d3 {

// A disturbance combination (SPEC 7.4): gust shape (rules::kGustShapes index) and base
// altitude, gust direction, misalignment azimuth.
struct GustCombo {
  int shape = 4;            // M300
  double base_km = 8;
  double gust_az_deg = 90;  // where the gust blows to, from the launch azimuth (0 = tailwind)
  double mis_az_deg = 45;   // misalignment azimuth about the body axis, from +pitch
  bool operator==(const GustCombo& o) const {
    return shape == o.shape && base_km == o.base_km && gust_az_deg == o.gust_az_deg && mis_az_deg == o.mis_az_deg;
  }
};
// A (shape, base altitude) of a design combination and, per gust direction
// (rules::kGustDirectionsDeg), the misalignment azimuth with the largest gust-window gimbal
// angle in W2 (used by F).
struct GustSite {
  int shape = 4;
  double base_km = 8;
  std::array<double, 4> worst_mis{45, 45, 45, 45};
  bool operator==(const GustSite& o) const {
    return shape == o.shape && base_km == o.base_km && worst_mis == o.worst_mis;
  }
};
// Values decided by this experiment (RESULTS.md), per rocket. The steps of d3_main
// (K, Q, W, D, U, R) recompute them and check these constants against the result;
// base_config() uses them.
struct Decided {
  double kick_deg = 0;    // theta_k (step K)
  double t_max_q = 0;     // nominal max-q time [s] (step Q; start of the first-result time gust)
  double kappa = 3;       // gain rule (step D)
  GustCombo angle_combo, rate_combo;   // design combinations (step W2)
  std::vector<GustCombo> extra_combos;  // added after a failed final check F, if any
  std::vector<GustSite> sites;          // (shape, H_b) of the design combinations, worst misalignments (W2)
  double gimbal_deg = 1e9, gimbal_rate_dps = 1e9;       // step U
  std::array<double, kMaxStages> rcs_py{}, rcs_roll{};  // thruster torques [N m] (step R)
  std::vector<GustCombo> combos() const;  // unique {angle, rate} + extra
};
const Decided& decided(const std::string& rocket);

// Base configuration of a rocket with the values decided in RESULTS.md (or provisional ones
// while the experiment runs). Disturbances off.
FlightConfig base_config(const VehicleSpec& v);

// Decision 0007 section 2.10 amends two rules of decision 0006 (confirmed 2026-12-14):
//   1. the gimbal integrator is kept (frozen) across the coast before a same-engine restart;
//      a stage separation still resets it (FlightConfig::keep_integrator_restart);
//   2. rocket A's natural-frequency floor is 2.5 rad/s (B keeps 2.0 rad/s).
// base_config() stays the configuration of decision 0006 as first decided: the D3 experiment's
// results and the D4 test V9 refer to it. The product applies the amendments through
// d4::baseline_flight_config (baseline.hpp, AscentSettings::amendment_0007); the experiments
// fly them with `keep_integ_restart=1 wn_min=2.5` (d3_control) or
// `keepig=1 d3.wn_min=2.5` (d4_guidance).
inline constexpr double kAmendedWnMinA = 2.5;  // [rad/s]
void apply_amendment_0007(FlightConfig& c);

// Applies "key=value" overrides. Throws on unknown keys.
void apply_setting(FlightConfig& c, const std::string& kv);
VehicleSpec rocket_by_name(const std::string& name);  // "A" or "B"

}  // namespace fts::d3
