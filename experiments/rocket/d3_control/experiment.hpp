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

// Values decided by this experiment (RESULTS.md), per rocket. The search steps (d3_main
// --only K,Q,D,T,G,R) recompute them; base_config() uses these constants.
struct Decided {
  double kick_deg = 0;     // theta_k (step K)
  double gust_start = 0;   // [s] max-q time of the nominal flight (step Q)
  double tau = 0.05;       // gimbal actuator time constant [s] (step T)
  double gimbal_deg = 1e9, gimbal_rate_dps = 1e9;  // limits (step G)
  std::array<double, kMaxStages> rcs_py{}, rcs_roll{};  // thruster torques [N m] (step R)
};
const Decided& decided(const std::string& rocket);

// Reference disturbances of SPEC 7 (test values, [가정]); gust start time per rocket.
Disturbances reference_disturbances(double gust_start);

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
