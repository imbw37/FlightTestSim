#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <string>

#include "fts/constants.hpp"
#include "fts/elements.hpp"
#include "fts/sim/temp_guidance.hpp"
#include "vehicle.hpp"

using namespace fts;
using namespace fts::sim;

namespace {
constexpr double kMu = c::GM_EARTH;
constexpr double kReq = 6378137.0;

double apogee_radius(const Vec3& r, const Vec3& v) {
  const Elements el = rv_to_elements({r, v}, kMu);
  return el.a * (1 + el.e);
}

d3::UpperStageInputs inputs(double t, const Vec3& r, const Vec3& v, bool engine_on, double prop = 2000,
                            double mass = 3000) {
  d3::UpperStageInputs s;
  s.t = t;
  s.r = r;
  s.v = v;
  s.mass = mass;
  s.prop_left = prop;
  s.stage = 1;
  s.engine_on = engine_on;
  return s;
}

// Point-mass flight of the last stage with the guidance in the loop: central gravity,
// vacuum thrust along the attitude, attitude turning towards the command at 2 deg/s (no
// steering: inertial velocity direction), RK4 with the decision held over each step.
struct PointMassResult {
  bool finished = false;
  int ignitions = 0, shutdowns = 0;
  double t = 0, a_before_finish = 0;
  Vec3 r, v;
  double prop = 0;
};

PointMassResult fly_point_mass(d3::UpperStageGuidance g, const d3::StageSpec& st, Vec3 r, Vec3 v,
                               double mass, double prop, double t, double t_max) {
  const double mdot = st.thrust_vac / (st.isp_vac * c::G0);
  const double dt = 0.01, rate = 2.0 * c::DEG;
  Vec3 att = normalized(v);
  bool on = true;
  PointMassResult out;
  auto accel = [&](const Vec3& rr, double m, bool burn) {
    const double rn = norm(rr);
    Vec3 a = rr * (-kMu / (rn * rn * rn));
    if (burn) a += att * (st.thrust_vac / m);
    return a;
  };
  while (t < t_max) {
    const d3::UpperStageDecision d = g(inputs(t, r, v, on, prop, mass));
    if (d.finished) {
      out.finished = true;
      break;
    }
    const bool now_on = d.engine_on && prop > 0;
    if (now_on && !on) ++out.ignitions;
    if (!now_on && on) ++out.shutdowns;
    on = now_on;
    const Vec3 target = d.steer ? normalized(d.thrust_dir_eci) : normalized(v);
    const double ang = std::acos(std::clamp(dot(att, target), -1.0, 1.0));
    if (ang > 1e-12) {
      const double f = std::min(1.0, rate * dt / ang);
      att = normalized(att + (target - att) * f);  // small steps: chord ~ arc
    }
    out.a_before_finish = rv_to_elements({r, v}, kMu).a;
    // RK4 on (r, v) with mass at the step start (mass change within 10 ms neglected)
    const Vec3 k1r = v, k1v = accel(r, mass, on);
    const Vec3 k2r = v + k1v * (dt / 2), k2v = accel(r + k1r * (dt / 2), mass, on);
    const Vec3 k3r = v + k2v * (dt / 2), k3v = accel(r + k2r * (dt / 2), mass, on);
    const Vec3 k4r = v + k3v * dt, k4v = accel(r + k3r * dt, mass, on);
    r += (k1r + 2.0 * k2r + 2.0 * k3r + k4r) * (dt / 6);
    v += (k1v + 2.0 * k2v + 2.0 * k3v + k4v) * (dt / 6);
    if (on) {
      const double dm = std::min(prop, mdot * dt);
      prop -= dm;
      mass -= dm;
    }
    t += dt;
  }
  out.t = t;
  out.r = r;
  out.v = v;
  out.prop = prop;
  return out;
}
}  // namespace

TEST_CASE("apogee cutoff") {
  MissionInputs in;  // circular 500 km
  auto g = make_temp_guidance(in, d3::rocket_a());
  const double r_t = kReq + 500e3;
  const Vec3 r{kReq + 150e3, 0, 0};
  const Vec3 v_low{0, 7600, 0}, v_high{0, 8000, 0};
  REQUIRE(apogee_radius(r, v_low) < r_t);
  REQUIRE(apogee_radius(r, v_high) > r_t);

  const auto d1 = g(inputs(100.0, r, v_low, true));
  CHECK(d1.engine_on);
  CHECK_FALSE(d1.steer);
  CHECK_FALSE(d1.finished);

  const auto d2 = g(inputs(100.001, r, v_high, true));
  CHECK_FALSE(d2.engine_on);
  CHECK_FALSE(d2.finished);
}

TEST_CASE("horizontal steering in coast") {
  MissionInputs in;
  auto g = make_temp_guidance(in, d3::rocket_a());
  const Vec3 r{kReq + 150e3, 1000e3, -300e3};
  const Vec3 v{120, 7900, 900};  // climbing, apogee well above 500 km, far from apogee
  REQUIRE(apogee_radius(r, v) > kReq + 500e3);
  REQUIRE(dot(r, v) > 0);

  const auto d1 = g(inputs(200.0, r, v, true));  // apogee reached: cut off
  CHECK_FALSE(d1.engine_on);
  const auto d2 = g(inputs(200.001, r + v * 1e-3, v, false));
  CHECK_FALSE(d2.engine_on);
  CHECK_FALSE(d2.finished);
  REQUIRE(d2.steer);
  const Vec3 u = normalized(d2.thrust_dir_eci);
  CHECK(std::fabs(dot(u, normalized(r + v * 1e-3))) < 1e-12);  // horizontal
  CHECK(std::fabs(dot(u, normalized(cross(r, v)))) < 1e-12);   // in the orbit plane
  CHECK(dot(u, v) > 0);                                         // direction of motion
}

TEST_CASE("circularization finishes at a >= r_t") {
  MissionInputs in;
  in.alt_km = 500;
  auto g = make_temp_guidance(in, d3::rocket_a());
  const double r_t = kReq + 500e3;
  const Vec3 r{r_t + 1e3, 0, 0};
  const double vc = std::sqrt(kMu / norm(r));
  // At apogee with sub-circular speed: the first burn is cut and the circularisation burn
  // starts at once (time to apogee 0).
  const auto d1 = g(inputs(300.0, r, {0, vc - 500, 0}, true));
  CHECK(d1.engine_on);
  CHECK(d1.steer);
  CHECK_FALSE(d1.finished);
  REQUIRE(rv_to_elements({r, {0, vc - 1, 0}}, kMu).a < r_t);
  const auto d2 = g(inputs(300.001, r, {0, vc - 1, 0}, true));
  CHECK(d2.engine_on);
  CHECK_FALSE(d2.finished);
  REQUIRE(rv_to_elements({r, {0, vc + 1, 0}}, kMu).a >= r_t);
  const auto d3 = g(inputs(300.002, r, {0, vc + 1, 0}, true));
  CHECK(d3.finished);
  CHECK_FALSE(d3.engine_on);
}

TEST_CASE("elliptical target finishes at the apogee cutoff") {
  MissionInputs in;
  in.kind = TargetKind::Elliptical;
  in.perigee_km = 150;
  in.apogee_km = 800;
  auto g = make_temp_guidance(in, d3::rocket_a());
  const Vec3 r{kReq + 150e3, 0, 0};
  CHECK(g(inputs(100.0, r, {0, 7600, 0}, true)).engine_on);
  const auto d = g(inputs(100.001, r, {0, 8000, 0}, true));  // apogee 810 km
  CHECK(d.finished);
  CHECK_FALSE(d.engine_on);
}

TEST_CASE("no propellant and engine off finishes") {
  MissionInputs in;
  auto g = make_temp_guidance(in, d3::rocket_a());
  const auto d = g(inputs(100.0, {kReq + 150e3, 0, 0}, {0, 7000, 0}, false, 0.0));
  CHECK(d.finished);
}

TEST_CASE("falling back below 100 km finishes") {
  MissionInputs in;
  auto g = make_temp_guidance(in, d3::rocket_a());
  const Vec3 r{kReq + 99e3, 0, 0};
  CHECK(g(inputs(150.0, r, {200, 2500, 0}, true)).engine_on);  // still climbing: burn on
  const auto d = g(inputs(400.0, r, {-200, 2500, 0}, true));   // falling back: ascent failed
  CHECK(d.finished);
  CHECK_FALSE(d.engine_on);
}

TEST_CASE("point-mass flights reach near-circular target orbits") {
  // States at the last-stage ignition of the 6DOF ascents (default site and date, captured
  // from d3::Flight at commit 8a859ba): A 300 kg at t = 157.1 s, B 5,000 kg at t = 362.6 s.
  struct Case {
    std::string name;
    d3::VehicleSpec v;
    double payload, alt_km, t, mass;
    Vec3 r, vel;
  };
  const Case cases[] = {
      {"A 500 km", d3::rocket_a(), 300, 500, 157.123, 3280.0,
       {5270932.412490, 145802.009082, 3751428.732824},
       {368.377288, 2289.013342, 2245.348789}},
      {"A 400 km", d3::rocket_a(), 300, 400, 157.123, 3280.0,
       {5270932.412490, 145802.009082, 3751428.732824},
       {368.377288, 2289.013342, 2245.348789}},
      {"B 400 km", d3::rocket_b(), 5000, 400, 362.556, 11700.0,
       {5105515.858623, 768968.594295, 4193772.630427},
       {-2087.776388, 4736.253473, 2781.427964}},
      {"B 600 km", d3::rocket_b(), 5000, 600, 362.556, 11700.0,
       {5105515.858623, 768968.594295, 4193772.630427},
       {-2087.776388, 4736.253473, 2781.427964}},
  };
  for (const Case& k : cases) {
    CAPTURE(k.name);
    MissionInputs in;
    in.rocket = k.v.name == "A" ? RocketId::A : RocketId::B;
    in.payload_kg = k.payload;
    in.alt_km = k.alt_km;
    const d3::StageSpec& st = k.v.stages.back();
    const auto res = fly_point_mass(make_temp_guidance(in, k.v), st, k.r, k.vel, k.mass, st.prop_mass,
                                    k.t, k.t + 3000);
    REQUIRE(res.finished);
    CHECK(res.ignitions == 1);  // one re-ignition after the coast
    CHECK(res.shutdowns == 1);  // the first-burn cutoff
    const double r_t = kReq + k.alt_km * 1e3;
    const Elements el = rv_to_elements({res.r, res.v}, kMu);
    CHECK(el.a >= r_t);                     // cut off at a >= r_t ...
    CHECK(res.a_before_finish < r_t);       // ... on the step where it was crossed
    const double peri = (el.a * (1 - el.e) - kReq) / 1e3, apo = (el.a * (1 + el.e) - kReq) / 1e3;
    MESSAGE(k.name << ": " << peri << " x " << apo << " km, prop left " << res.prop << " kg, t " << res.t);
    CHECK(std::fabs(peri - k.alt_km) < 20.0);
    CHECK(std::fabs(apo - k.alt_km) < 20.0);
  }
}
