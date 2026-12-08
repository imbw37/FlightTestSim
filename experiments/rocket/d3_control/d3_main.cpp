// D3 attitude-control experiment program (SPEC.md in this folder).
//
//   d3_control [results_dir] [--only NAME[,NAME...]]
//
// NAME: M1 J1 J2 A0 A1 A2 (more are added by later stages). Default results_dir: "results" under this
// target's build directory, so a bare run does not overwrite the committed files. To
// regenerate them, pass experiments/rocket/d3_control/results explicitly.
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <string>

#include "report.hpp"
#include "tests.hpp"

#ifndef D3_RESULTS_DIR
#define D3_RESULTS_DIR "results"
#endif

namespace fs = std::filesystem;
using namespace fts::d3;

int main(int argc, char** argv) {
  fs::path dir = D3_RESULTS_DIR;
  std::set<std::string> only;
  const char* usage = "usage: d3_control [results_dir] [--only NAME[,NAME...]]\n";
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    if (a == "--only" && i + 1 < argc) {
      std::stringstream ss(argv[++i]);
      std::string item;
      while (std::getline(ss, item, ',')) only.insert(item);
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
    std::string verdicts;
    auto run = [&](const char* n, bool (*f)(const fs::path&)) {
      if (!want(n)) return;
      const bool ok = f(dir);
      verdicts += std::string(verdicts.empty() ? "" : ", ") + n + " " + verdict(ok);
    };
    run("M1", test_m1);
    run("J1", test_j1);
    run("J2", test_j2);
    run("A0", test_a0);
    run("A1", test_a1);
    run("A2", test_a2);
    say("== Verdicts ==");
    say("%s", verdicts.c_str());
    const std::string name = only.empty() ? "summary.txt" : "summary_partial.txt";
    std::ofstream(dir / name) << summary_text();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "d3_control: %s\n", e.what());
    return 1;
  }
  return 0;
}
