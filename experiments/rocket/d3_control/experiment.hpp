#pragma once
// Shared setup of the D3 flight experiments: the world, the decided (or provisional)
// parameters per rocket, the reference disturbances, reporting helpers.
#include <filesystem>
#include <array>
#include <map>
#include <string>
#include <vector>

#include "flight.hpp"

namespace fts::d3 {

const World& shared_world();  // one per process (NRLMSISE-00 is single-threaded)

// Values decided by this experiment (RESULTS.md), per rocket. The steps of d3_main
// (W, K, Q, T, G, H, S, R) recompute them and check these constants against the result;
// base_config() uses them.
struct Direction {          // disturbance directions (SPEC 7)
  double gust_az_deg = 90;  // where the gust blows to, from the launch azimuth (0 = tailwind)
  double mis_az_deg = 45;   // thrust-misalignment azimuth about the axis, from +pitch
  bool operator==(const Direction& o) const { return gust_az_deg == o.gust_az_deg && mis_az_deg == o.mis_az_deg; }
};
struct Decided {
  double kick_deg = 0;     // theta_k (step K)
  double gust_start = 0;   // [s] max-q time of the nominal flight (step Q)
  Direction dir_angle, dir_rate;      // sizing directions (step W): largest gimbal angle / rate
  std::vector<Direction> dir_extra;   // added after a failed final check (F), if any
  std::array<double, 4> worst_mis_for_gust{45, 45, 45, 45};  // per rules::kGustDirectionsDeg (step W)
  double tau = 0.05;       // gimbal actuator time constant [s] (step T)
  double theta_min_deg = 1e9, rate_min_dps = 1e9, s_min = 1;  // steps G, H, S
  double gimbal_deg = 1e9, gimbal_rate_dps = 1e9;  // decided limits = 1.5 s_min (theta_min, r_min)
  std::array<double, kMaxStages> rcs_py{}, rcs_roll{};  // thruster torques [N m] (step R)
  std::vector<Direction> sizing() const;      // unique {dir_angle, dir_rate} + dir_extra
  std::vector<Direction> angle_dirs() const;  // directions of the theta_min search (rules.hpp)
  std::vector<Direction> rate_dirs() const;   // directions of the r_min search (rules.hpp)
};
const Decided& decided(const std::string& rocket);

// Reference disturbances of SPEC 7 (test values, [가정]); gust start time per rocket.
Disturbances reference_disturbances(double gust_start);
// Settings that select a disturbance direction.
std::vector<std::string> direction_settings(const Direction& d);
std::string direction_label(const Direction& d);

// Base configuration of a rocket with the values decided in RESULTS.md (or provisional ones
// while the experiment runs). Disturbances off.
FlightConfig base_config(const VehicleSpec& v);

std::string describe(const FlightMetrics& m);
// Applies "key=value" overrides (exploration and the search steps). Throws on unknown keys.
void apply_setting(FlightConfig& c, const std::string& kv);
void write_log_csv(const std::filesystem::path& file, const Flight& f);

// Machine-readable metrics (child processes print one "METRICS k=v ..." line).
using MetricMap = std::map<std::string, double>;
MetricMap metrics_map(const Flight& f);
std::string metrics_line(const Flight& f);

// Parallel flights in separate processes (NRLMSISE-00 is not thread-safe). Each job runs
// `d3_control --run ROCKET --set k=v ...` and returns its metrics (empty map on failure).
struct Job {
  std::string rocket;  // "A" or "B"
  std::vector<std::string> settings;
  std::string log_file;  // optional time-history CSV
};
void set_executable(const std::string& path);
int default_jobs();
std::vector<MetricMap> run_parallel(const std::vector<Job>& jobs, int nproc = 0);
FlightConfig job_config(const Job& j);
VehicleSpec rocket_by_name(const std::string& name);
void print_events(const Flight& f);

}  // namespace fts::d3
