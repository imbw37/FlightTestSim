// D3 attitude-control experiment program (SPEC.md in this folder).
//
//   d3_control [results_dir] [--only NAME[,NAME...]] [--jobs N] [--cache FILE]
//
// NAME: tests M1 J1 J1b J2 A0 A1 A2 W0 C2 G1 S1, decision steps K Q W D U R, final check F,
// reported variants V, tests C1 N1 BX. Without --only every step runs in
// that order (summary.txt); see RESULTS.md. --cache FILE keeps flight results between runs
// (development only; the committed results come from a run without it).
// Exit status: 0 = every verdict PASS, 4 = a verdict FAIL or a step ended with an error,
// 1 = program error, 2 = bad option, 3 = a child flight failed in --batch.
// Default results_dir: "results" under this target's build directory, so a bare run does
// not overwrite the committed files. To regenerate them, pass
// experiments/rocket/d3_control/results explicitly.
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <string>

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include "experiment.hpp"
#include "flights.hpp"
#include "report.hpp"
#include "tests.hpp"

#ifndef D3_RESULTS_DIR
#define D3_RESULTS_DIR "results"
#endif

namespace fs = std::filesystem;
using namespace fts::d3;

int main(int argc, char** argv) {
  fs::path dir = D3_RESULTS_DIR;
  {
    std::error_code ec;
    const fs::path self = fs::canonical("/proc/self/exe", ec);
    set_executable(ec ? fs::absolute(argv[0]).string() : self.string());
  }
  std::set<std::string> only;
  const char* usage = "usage: d3_control [results_dir] [--only NAME[,NAME...]] [--jobs N] [--cache FILE]\n";
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--jobs" && i + 1 < argc) {
      set_jobs(std::atoi(argv[++i]));
    } else if (a == "--cache" && i + 1 < argc) {
      set_cache_file(argv[++i]);
    } else if (a == "--only" && i + 1 < argc) {
      std::stringstream ss(argv[++i]);
      std::string item;
      while (std::getline(ss, item, ',')) only.insert(item);
    } else if (a == "--probe" && i + 1 < argc) {
      // exploration: d3_control --probe A|B [--set k=v ...] (time history probe_<rocket>.csv)
      const std::string rk = argv[++i];
      FlightConfig c = base_config(rk == "A" ? rocket_a() : rocket_b());
      for (int j = i + 1; j < argc; ++j) {
        const std::string aj = argv[j];
        if (aj == "--set" && j + 1 < argc) apply_setting(c, argv[j + 1]);
      }
      Flight f(c, shared_world());
      f.run();
      print_events(f);
      say("%s", describe(f.metrics()).c_str());
      const State& y = f.state();
      say("final: speed %.1f m/s, flight-path angle %.3f deg", norm(y.v),
          std::asin(dot(y.r, y.v) / (norm(y.r) * norm(y.v))) * 180.0 / 3.14159265358979323846);
      fs::create_directories(dir);
      write_log_csv(dir / ("probe_" + rk + ".csv"), f);
      return 0;
    } else if (a == "--run" && i + 1 < argc) {
      // child mode: d3_control --run A|B [--set k=v ...] [--log file]
      Job j;
      j.rocket = argv[++i];
      for (int k = i + 1; k < argc; ++k) {
        const std::string ak = argv[k];
        if (ak == "--set" && k + 1 < argc) j.settings.push_back(argv[++k]);
        else if (ak == "--log" && k + 1 < argc) j.log_file = argv[++k];
      }
      FlightConfig c = job_config(j);
      if (j.log_file.empty()) c.log_dt = -1;
      Flight f(c, shared_world());
      f.run();
      if (!j.log_file.empty()) write_log_csv(j.log_file, f);
      std::printf("%s\n", metrics_line(f).c_str());
      return 0;
    } else if (a == "--batch" && i + 1 < argc) {
      // exploration: each line "label rocket k=v k=v ..." ; runs in parallel, prints a table
      std::ifstream in(argv[++i]);
      std::vector<Job> jobs;
      std::vector<std::string> labels;
      std::string line;
      while (std::getline(in, line)) {
        std::istringstream ss(line);
        std::string label, rocket, kv;
        if (!(ss >> label >> rocket) || label[0] == '#') continue;
        Job j;
        j.rocket = rocket;
        while (ss >> kv) j.settings.push_back(kv);
        jobs.push_back(j);
        labels.push_back(label);
      }
      std::vector<MetricMap> res;
      try {
        res = run_parallel(jobs);
      } catch (const std::exception& e) {  // a failed child flight: say which, exit non-zero
        std::fprintf(stderr, "d3_control --batch: %s\n", e.what());
        return 3;
      }
      std::printf("%-22s %6s %6s %6s %6s %6s %6s %6s %6s %6s %7s %6s %6s %6s %5s\n", "label", "errOut", "tOut",
                  "errWin", "stage1", "gwErr", "ignit", "aMaxq", "gimb", "gRate", "gwGimb", "gwRate", "PM", "GR",
                  "pass");
      for (std::size_t k = 0; k < jobs.size(); ++k) {
        const auto& m = res[k];
        auto g = [&](const char* n) { auto it = m.find(n); return it == m.end() ? -1.0 : it->second; };
        std::printf("%-22s %6.3f %6.1f %6.3f %6.3f %6.3f %6.3f %6.2f %6.3f %7.2f %6.3f %6.2f %6.1f %6.2f %5.0f\n",
                    labels[k].c_str(), g("err_out"), g("t_err_out"), g("err_win"), g("err_stage1"), g("gw_err"),
                    g("err_ignition"), g("alpha_maxq"), g("gimbal_max"), g("gimbal_rate_max"), g("gw_gimbal"),
                    g("gw_rate"), g("pm_min"), std::min(g("gr_min"), 99.0), g("pass"));
      }
      return 0;
    } else if (a == "--full") {
    } else if (a == "--set" && i + 1 < argc) {
      ++i;
    } else if (a == "-h" || a == "--help") {
      std::fputs(usage, stdout);
      return 0;
    } else if (!a.empty() && a[0] == '-') {
      std::fprintf(stderr, "d3_control: unknown option %s\n%s", a.c_str(), usage);
      return 2;
    } else {
      dir = a;
    }
  }
  auto want = [&](const char* n) { return only.empty() || only.count(n) > 0; };
  fs::create_directories(dir);
  try {
    say("D3 attitude-control experiment (SPEC.md)");
    say("");
    print_assumptions();
    std::string verdicts;
    bool any_fail = false;
    auto run = [&](const char* n, bool (*f)(const fs::path&)) {
      if (!want(n)) return;
      bool ok = false;
      try {
        ok = f(dir);
      } catch (const std::exception& e) {  // e.g. a failed child flight: the step fails, loudly
        say("%s FAILED WITH AN ERROR: %s", n, e.what());
        say("");
        ok = false;
      }
      if (!ok) any_fail = true;
      verdicts += std::string(verdicts.empty() ? "" : ", ") + n + " " + verdict(ok);
    };
    run("M1", test_m1);
    run("J1", test_j1);
    run("J1b", test_j1b);
    run("J2", test_j2);
    run("A0", test_a0);
    run("A1", test_a1);
    run("A2", test_a2);
    run("W0", test_w0);
    run("C2", test_c2);
    run("G1", test_g1);
    run("S1", test_s1);
    run("K", step_kick);
    run("Q", step_nominal);
    run("W", step_scan);
    run("D", step_design);
    run("U", step_use);
    run("R", step_rcs);
    run("F", step_flights);
    run("V", step_variants);
    run("C1", test_c1);
    run("N1", test_n1);
    run("BX", test_bracket_check);
    say("== Verdicts ==");
    say("%s", verdicts.c_str());
    say("flights computed %ld, served from the cache %ld", flights_run(), flights_cached());
    std::string name = "summary.txt";
    if (!only.empty()) {
      name = "summary";
      for (const std::string& o : only) name += "_" + o;
      name += ".txt";
    }
    std::ofstream(dir / name) << summary_text();
    if (any_fail) return 4;  // a verdict is FAIL or a step ended with an error
  } catch (const std::exception& e) {
    std::fprintf(stderr, "d3_control: %s\n", e.what());
    return 1;
  }
  return 0;
}
