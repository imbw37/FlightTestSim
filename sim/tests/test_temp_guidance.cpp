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

TEST_CASE("target azimuth") {
  const double d = c::DEG;
  // sin(az) = cos(i) / cos(lat), ascending = northward branch
  CHECK(target_azimuth(0.0, 51.6 * d, true) / d == doctest::Approx(38.4).epsilon(1e-12));
  CHECK(target_azimuth(35.0 * d, 51.6 * d, true) / d == doctest::Approx(49.31292555).epsilon(1e-9));
  CHECK(target_azimuth(35.0 * d, 51.6 * d, false) / d == doctest::Approx(180.0 - 49.31292555).epsilon(1e-9));
  CHECK(target_azimuth(-35.0 * d, 51.6 * d, true) / d == doctest::Approx(49.31292555).epsilon(1e-9));
  CHECK(target_azimuth(0.0, 98.0 * d, true) / d == doctest::Approx(-8.0).epsilon(1e-12));  // retrograde: north-west
  // latitude beyond the inclination: no solution, due east (prograde) / due west (retrograde)
  for (bool asc : {true, false}) {
    CAPTURE(asc);
    const double east = target_azimuth(55.0 * d, 51.6 * d, asc);
    CHECK(std::isfinite(east));
    CHECK(east / d == doctest::Approx(90.0));
    CHECK(target_azimuth(-55.0 * d, 51.6 * d, asc) / d == doctest::Approx(90.0));
    CHECK(target_azimuth(85.0 * d, 98.0 * d, asc) / d == doctest::Approx(-90.0));
    // at the vertex (lat == i): due east, finite
    const double vertex = target_azimuth(51.6 * d, 51.6 * d, asc);
    CHECK(std::isfinite(vertex));
    CHECK(vertex / d == doctest::Approx(90.0).epsilon(1e-6));
  }
}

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
  CHECK_FALSE(d1.finished);
  REQUIRE(d1.steer);  // flight-path angle of the velocity (0 here), horizontal part aimed at 51.6 deg
  const Vec3 u = normalized(d1.thrust_dir_eci);
  CHECK(std::fabs(dot(u, normalized(r))) < 1e-12);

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

TEST_CASE("elliptical burn aims its horizontal component at the target azimuth") {
  MissionInputs in;
  in.kind = TargetKind::Elliptical;
  in.perigee_km = 200;
  in.apogee_km = 35786;
  in.incl_deg = 51.6;
  auto g = make_temp_guidance(in, d3::rocket_b());
  // on the equator moving due east and climbing (inclination 0)
  const Vec3 r{kReq + 200e3, 0, 0};
  const Vec3 v{300, 7000, 0};
  const auto d = g(inputs(400.0, r, v, true));
  CHECK(d.engine_on);
  REQUIRE(d.steer);
  const Vec3 u = normalized(d.thrust_dir_eci);
  const Vec3 up = normalized(r);
  CHECK(dot(u, up) == doctest::Approx(dot(normalized(v), up)));  // flight-path angle of the velocity
  const Vec3 h = normalized(u - dot(u, up) * up);
  // velocity-to-gain: the GTO-ellipse speed at this radius along the 38.4 deg azimuth (north
  // = +z, east = +y here) minus the horizontal velocity
  const double ra = kReq + 35786e3, rr = norm(r);
  const double vt = std::sqrt(kMu * (2.0 / rr - 2.0 / (rr + ra)));
  const double az = 38.4 * c::DEG;
  const Vec3 go = Vec3{0, vt * std::sin(az), vt * std::cos(az)} - Vec3{0, v.y, v.z};
  CHECK(dot(h, normalized(go)) == doctest::Approx(1.0).epsilon(1e-12));
  CHECK(h.z > 0.5);  // turns towards the 51.6 deg plane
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
  // States at the last-stage ignition of the 6DOF ascents (default site and date), captured
  // from d3::Flight:
  //   - launch-azimuth speed of Ruling 8 (A 2,013.6, B 2,230.9 m/s): small plane residual
  //     (osculating i 51.53 / 51.49 deg);
  //   - circular-speed launch azimuth (commit 8a859ba): about 3.6 deg plane error (i 47.96 /
  //     48.36 deg), a stress case for the plane correction.
  // A 300 kg at t = 157.1 s, B 5,000 kg at t = 362.6 s.
  struct Case {
    std::string name;
    d3::VehicleSpec v;
    double payload, alt_km, t, mass;
    Vec3 r, vel;
  };
  const Vec3 a_r{5266325.766867, 137786.871859, 3757832.414080}, a_v{261.923563, 2106.798339, 2402.976741};
  const Vec3 b_r{5074921.156610, 719423.153622, 4237922.351272}, b_v{-2293.032570, 4420.381943, 3081.970191};
  const Vec3 a_r0{5270932.412490, 145802.009082, 3751428.732824}, a_v0{368.377288, 2289.013342, 2245.348789};
  const Vec3 b_r0{5105515.858623, 768968.594295, 4193772.630427}, b_v0{-2087.776388, 4736.253473, 2781.427964};
  const Case cases[] = {
      {"A 500 km", d3::rocket_a(), 300, 500, 157.123, 3280.0, a_r, a_v},
      {"B 400 km", d3::rocket_b(), 5000, 400, 362.556, 11700.0, b_r, b_v},
      {"A 500 km, 3.6 deg plane error", d3::rocket_a(), 300, 500, 157.123, 3280.0, a_r0, a_v0},
      {"A 400 km, 3.6 deg plane error", d3::rocket_a(), 300, 400, 157.123, 3280.0, a_r0, a_v0},
      {"B 400 km, 3.6 deg plane error", d3::rocket_b(), 5000, 400, 362.556, 11700.0, b_r0, b_v0},
      {"B 600 km, 3.6 deg plane error", d3::rocket_b(), 5000, 600, 362.556, 11700.0, b_r0, b_v0},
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
    MESSAGE(k.name << ": " << peri << " x " << apo << " km, i " << el.i / c::DEG << " deg, prop left " << res.prop
                   << " kg, t " << res.t);
    CHECK(std::fabs(peri - k.alt_km) < 20.0);
    CHECK(std::fabs(apo - k.alt_km) < 20.0);
    CHECK(std::fabs(el.i / c::DEG - 51.6) <= 0.3);  // plane corrected in the circularisation burn
  }
}

TEST_CASE("circularisation from above the target radius nulls the radial rate") {
  // 6DOF B 1,000 kg, 3,103.5 km (the range table's time edge): during the 2,165 s coast the
  // osculating apogee drifted 6 km above r_t, and the circularisation starts there. The cubic
  // radius profile then asked for about -18 m/s^2 (6 d2 / T^2 with d2 = -7 km, T = 48 s),
  // dived at the pitch limit and was cut off at a >= r_t with v_r = -175 m/s: 2,847 x 3,360 km.
  // Here: the same stage and mass, central gravity, a 51.6 deg orbit whose apogee is 6 km above
  // r_t (perigee and semi-major axis as in that flight), 300 s before the apogee.
  MissionInputs in;
  in.rocket = RocketId::B;
  in.payload_kg = 1000;
  in.alt_km = 3103.5;
  const d3::VehicleSpec b = d3::rocket_b();
  const d3::StageSpec& st = b.stages.back();
  const double r_t = kReq + in.alt_km * 1e3;
  const double r_a = r_t + 6e3, a = kReq - 1933.9e3 + in.alt_km * 1e3 + 6e3;  // a - r_t = -1,934 km
  const double e = r_a / a - 1.0;
  const double n = std::sqrt(kMu / (a * a * a));
  const State6 s = elements_to_rv({a, e, 51.6 * c::DEG, 0.3, 1.2, c::PI - 300.0 * n}, kMu);
  REQUIRE(apogee_radius(s.r, s.v) == doctest::Approx(r_a));
  const double mass = 4874.5, prop = 3174.5;
  const auto res = fly_point_mass(make_temp_guidance(in, b), st, s.r, s.v, mass, prop, 2347.2, 2347.2 + 2000);
  REQUIRE(res.finished);
  const Elements el = rv_to_elements({res.r, res.v}, kMu);
  const double peri = (el.a * (1 - el.e) - kReq) / 1e3, apo = (el.a * (1 + el.e) - kReq) / 1e3;
  MESSAGE("from 6 km above r_t: " << peri << " x " << apo << " km, prop left " << res.prop << " kg");
  CHECK(std::fabs(peri - in.alt_km) < 20.0);
  CHECK(std::fabs(apo - in.alt_km) < 20.0);
}
