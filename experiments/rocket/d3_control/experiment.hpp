#pragma once
// Shared setup of the D3 flight experiments: the world, the decided (or provisional)
// parameters per rocket, the disturbance settings, parallel flights with a result cache,
// reporting helpers.
#include <array>
#include <filesystem>
#include <map>
#include <string>
#include <vector>

#include "decided_config.hpp"
#include "flight.hpp"

namespace fts::d3 {

const World& shared_world();  // one per process (NRLMSISE-00 is single-threaded)

std::vector<std::string> combo_settings(const GustCombo& c);  // gust + misalignment azimuth
std::string combo_label(const GustCombo& c);                  // "M300@8km g90/m45"
std::string site_label(int shape, double base_km);            // "M300@8km"

// Settings for the reference disturbances of SPEC 7 without the gust: misalignment 0.40 deg,
// separation rate 2 deg/s (pitch and yaw).
std::vector<std::string> disturbance_settings();
// Gimbal and thrusters unlimited (steps W, D, U).
std::vector<std::string> unlimited_settings();

std::string describe(const FlightMetrics& m);
void write_log_csv(const std::filesystem::path& file, const Flight& f);
// Every field of the configuration that can change a flight (result-cache key).
std::string config_key(const FlightConfig& c);

// Machine-readable metrics (child processes print one "METRICS k=v ..." line).
using MetricMap = std::map<std::string, double>;
MetricMap metrics_map(const Flight& f);
std::string metrics_line(const Flight& f);

// Parallel flights in separate processes (NRLMSISE-00 is not thread-safe). Each job runs
// `d3_control --run ROCKET --set k=v ...` and returns its metrics.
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
void print_events(const Flight& f);

}  // namespace fts::d3
