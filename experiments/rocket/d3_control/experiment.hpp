#pragma once
// Shared setup of the D3 flight experiments: the world, the decided (or provisional)
// parameters per rocket, the disturbance settings, parallel flights with a result cache,
// reporting helpers.
#include <array>
#include <filesystem>
#include <map>
#include <string>
#include <vector>

#include "flight.hpp"

namespace fts::d3 {

const World& shared_world();  // one per process (NRLMSISE-00 is single-threaded)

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
std::vector<std::string> combo_settings(const GustCombo& c);  // gust + misalignment azimuth
std::string combo_label(const GustCombo& c);                  // "M300@8km g90/m45"
std::string site_label(int shape, double base_km);            // "M300@8km"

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

// Settings for the reference disturbances of SPEC 7 without the gust: misalignment 0.40 deg,
// separation rate 2 deg/s (pitch and yaw).
std::vector<std::string> disturbance_settings();
// Gimbal and thrusters unlimited (steps W, D, U).
std::vector<std::string> unlimited_settings();

// Base configuration of a rocket with the values decided in RESULTS.md (or provisional ones
// while the experiment runs). Disturbances off.
FlightConfig base_config(const VehicleSpec& v);

std::string describe(const FlightMetrics& m);
// Applies "key=value" overrides. Throws on unknown keys.
void apply_setting(FlightConfig& c, const std::string& kv);
void write_log_csv(const std::filesystem::path& file, const Flight& f);
// Every field of the configuration that can change a flight (result-cache key).
std::string config_key(const FlightConfig& c);

// Machine-readable metrics (child processes print one "METRICS k=v ..." line).
using MetricMap = std::map<std::string, double>;
MetricMap metrics_map(const Flight& f);
std::string metrics_line(const Flight& f);

// Parallel flights in separate processes (NRLMSISE-00 is not thread-safe). Each job runs
// `d3_control --run ROCKET --set k=v ...` and returns its metrics (empty map on failure).
// Results are cached by config_key + log file + kFlightCodeVersion: in memory for the
// process and, with set_cache_file(), in a file that later processes reuse. A child that fails
// (no METRICS line or a non-zero exit status) makes run_parallel throw std::runtime_error naming
// the flight(s).
struct Job {
  std::string rocket;  // "A" or "B"
  std::vector<std::string> settings;
  std::string log_file;  // optional time-history CSV
};
void set_executable(const std::string& path);
void set_jobs(int n);
void set_cache_file(const std::string& path);
int default_jobs();
std::vector<MetricMap> run_parallel(const std::vector<Job>& jobs, int nproc = 0);
long flights_run();     // flights actually computed by this process
long flights_cached();  // served from the cache
FlightConfig job_config(const Job& j);
VehicleSpec rocket_by_name(const std::string& name);
void print_events(const Flight& f);

}  // namespace fts::d3
