// Coordinator's check of the coast attitude through the product's run_mission for any target
// (decision 0007 section 3.9). Not built by CMake: compile it against the libraries of a build
// tree (fts_sim, fts_d4_guidance, fts_d3_control, fts_d2_aero, fts_physics, nrlmsise00) with
// the include directories of sim/tests and -DFTS_DATA_DIR="<repository>/data".
// Arguments: rocket=0|1 (A|B) alt=<km> inc=<deg> payload=<kg> lat=<deg>. Output: product_flights.txt.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "fts/sim/mission.hpp"
#include "baseline.hpp"

using namespace fts;
using namespace fts::sim;

int main(int argc, char** argv) {
  MissionInputs in;
  in.orbit_days = 0.02;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    const auto eq = a.find('=');
    if (eq == std::string::npos) return 2;
    const std::string k = a.substr(0, eq);
    const double x = std::atof(a.c_str() + eq + 1);
    if (k == "rocket") in.rocket = x == 0 ? RocketId::A : RocketId::B;
    else if (k == "payload") in.payload_kg = x;
    else if (k == "alt") { in.kind = TargetKind::Circular; in.alt_km = x; }
    else if (k == "inc") in.incl_deg = x;
    else if (k == "lat") in.site_lat_deg = x;
    else return 2;
  }
  MissionProgress p;
  std::atomic<bool> cancel{false};
  const MissionResult r = run_mission(in, FTS_DATA_DIR, p, cancel);
  std::printf("error '%s' reached %d met %d da_m %.6f de %.3e di_deg %.3e\n", r.error_ko.c_str(),
              r.insertion.reached_orbit, r.insertion.target_met, r.insertion.da_m, r.insertion.de, r.insertion.di_deg);
  double tc = -1, tig = -1;
  for (const MissionEvent& e : r.events) {
    std::printf("  %.1f %s\n", e.t, e.label_ko.c_str());
    if (e.label_ko == "관성 비행") tc = e.t;
    if (tc >= 0 && tig < 0 && e.label_ko == "재점화") tig = e.t;
  }
  if (tc < 0 || tig < 0) return 0;
  const double deg = 3.14159265358979323846 / 180.0;
  const auto angle = [](const Vec3& a, const Vec3& b) {
    return std::acos(std::clamp(dot(a, b) / (norm(a) * norm(b)), -1.0, 1.0));
  };
  const double t_turn = tig - d4::kProductCoastAlign;
  const AscentSample* at_ig = nullptr;
  const AscentSample* before = nullptr;
  for (const AscentSample& s : r.ascent) {
    if (s.t <= t_turn - 1) before = &s;
    if (s.t <= tig) at_ig = &s;
  }
  const Vec3 nose_ig = d3::rotate(at_ig->q, {1, 0, 0});
  double w = 0, side = 0, side2 = 0, hold = 0, fpa = 0, amax = 0, alt90 = -1;
  int n = 0, nh = 0;
  for (const AscentSample& s : r.ascent) {
    const Vec3 nose = d3::rotate(s.q, {1, 0, 0});
    if (s.t >= tc + 30 && s.t <= t_turn - 1) {
      w = std::max(w, angle(nose, s.v));
      side = std::max(side, angle(d3::rotate(s.q, {0, 0, 1}), -1.0 * s.r));
      {
        const Vec3 vh = s.v / norm(s.v);
        const Vec3 down_perp = -1.0 * s.r + dot(s.r, vh) * vh;  // nadir, the part across the velocity
        side2 = std::max(side2, angle(d3::rotate(s.q, {0, 0, 1}), down_perp));
        if (s.alpha_deg > 90 && alt90 < 0) alt90 = s.alt_km;
      }
      fpa = std::max(fpa, std::fabs(std::asin(dot(s.v, s.r) / (norm(s.v) * norm(s.r)))));
      amax = std::max(amax, static_cast<double>(s.alpha_deg));
      ++n;
    }
    if (s.t >= t_turn + 15 && s.t <= tig) { hold = std::max(hold, angle(nose, nose_ig)); ++nh; }
  }
  std::printf("+z to the nadir across the velocity: max %.3f deg; alpha first above 90 deg at altitude %.0f km\n", side2 / deg, alt90);
  std::printf("coast %.1f .. %.1f s (%.2f h): nose-velocity max %.5f deg, +z to nadir max %.3f deg, flight-path angle max %.2f deg, "
              "displayed alpha max %.2f deg, %d samples; turn %.3f deg; hold max %.2e deg over %d samples\n",
              tc, tig, (tig - tc) / 3600, w / deg, side / deg, fpa / deg, amax, n,
              angle(d3::rotate(before->q, {1, 0, 0}), nose_ig) / deg, hold / deg, nh);
  return 0;
}
