#include "fts/orbit_mission.hpp"

#include <cmath>
#include <stdexcept>

#include "fts/constants.hpp"
#include "fts/elements.hpp"
#include "fts/ephemeris.hpp"

namespace fts {

namespace {

void validate(const OrbitScenario& sc) {
  if (!(sc.gravity_degree >= 2 && sc.gravity_degree <= 120))
    throw std::invalid_argument("gravity_degree(degree)는 2~120 이어야 합니다");
  if (!(sc.rtol >= 1e-15 && sc.rtol <= 1e-6))
    throw std::invalid_argument("rtol은 1e-15~1e-6 이어야 합니다");
  if (!(sc.max_days > 0 && sc.max_days <= 7305))
    throw std::invalid_argument("max_days는 (0, 7305] 이어야 합니다");
  if (!(sc.sat.drag_bc >= 0)) throw std::invalid_argument("drag_bc는 0 이상이어야 합니다");
  if (!(sc.sat.srp_bc >= 0)) throw std::invalid_argument("srp_bc는 0 이상이어야 합니다");
  if (!(sc.snapshot_interval > 0 && std::isfinite(sc.snapshot_interval)))
    throw std::invalid_argument("snapshot_interval은 0보다 커야 합니다");
  if (!std::isfinite(sc.t0)) throw std::invalid_argument("t0(시작 시각)은 유한한 값이어야 합니다");
  if (!std::isfinite(sc.initial.r.x + sc.initial.r.y + sc.initial.r.z + sc.initial.v.x + sc.initial.v.y + sc.initial.v.z))
    throw std::invalid_argument("initial(처음 상태)은 유한한 값이어야 합니다");
}

// Time-weighted accumulator for one day of osculating quantities.
struct DayAccumulator {
  double w = 0, alt = 0, peri = 0, apo = 0, a = 0, e = 0, inc = 0, raan = 0, f107 = 0;

  void add(double dt, double alt_km, double peri_km, double apo_km, double a_km, double ecc,
           double inc_deg, double raan_deg, double f) {
    w += dt;
    alt += dt * alt_km;
    peri += dt * peri_km;
    apo += dt * apo_km;
    a += dt * a_km;
    e += dt * ecc;
    inc += dt * inc_deg;
    raan += dt * raan_deg;
    f107 += dt * f;
  }

  DailyMean mean(int day) const {
    return {day, alt / w, peri / w, apo / w, a / w, e / w, inc / w, raan / w, f107 / w};
  }
};

}  // namespace

OrbitResult run_orbit(const OrbitScenario& sc, const GravityField& gravity,
                      const Progress& progress, const std::atomic<bool>* cancel,
                      const std::function<void(const DailyMean&)>& on_day) {
  validate(sc);

  const Ephemeris eph(sc.epoch);
  const Atmosphere atm(eph, sc.solar);
  const OrbitForceModel model{&gravity, sc.gravity_degree, &eph, &atm, sc.sat, sc.third_body, sc.srp};

  OrbitResult res;
  double y[6] = {sc.initial.r.x, sc.initial.r.y, sc.initial.r.z,
                 sc.initial.v.x, sc.initial.v.y, sc.initial.v.z};
  auto state_of = [](const double* p) {
    return State6{{p[0], p[1], p[2]}, {p[3], p[4], p[5]}};
  };
  auto geodetic_alt = [&](double t, const State6& s) {
    return ecef_to_geodetic(eci_to_ecef(s.r, eph.earth_rotation_angle(t))).h;
  };

  res.snapshots.push_back({sc.t0, sc.initial});
  if (geodetic_alt(sc.t0, sc.initial) < sc.reentry_altitude) {
    res.reentered = true;
    res.end_time = sc.t0;
    return res;
  }

  const double t_span = sc.max_days * c::DAY;
  const double t_end = sc.t0 + t_span;
  const Deriv f = [&](double t, const double* p, double* dy) {
    const State6 s = state_of(p);
    const Vec3 a = model.accel(t, s);
    dy[0] = s.v.x;
    dy[1] = s.v.y;
    dy[2] = s.v.z;
    dy[3] = a.x;
    dy[4] = a.y;
    dy[5] = a.z;
  };

  DayAccumulator acc;
  int day = 1;
  auto add_day = [&](const DailyMean& d) {
    res.daily.push_back(d);
    if (on_day) on_day(d);
  };
  double t_prev = sc.t0;
  double raan_prev = rv_to_elements(sc.initial, c::GM_EARTH).raan;
  double raan_unw = raan_prev;

  const StepCallback cb = [&](double t, const double* p) {
    const State6 s = state_of(p);
    const double alt = geodetic_alt(t, s);
    const Elements el = rv_to_elements(s, c::GM_EARTH);
    raan_unw += std::remainder(el.raan - raan_prev, 2 * c::PI);
    raan_prev = el.raan;
    const double dt = t - t_prev;
    t_prev = t;
    acc.add(dt, alt / 1e3, (el.a * (1 - el.e) - c::WGS84_A) / 1e3,
            (el.a * (1 + el.e) - c::WGS84_A) / 1e3, el.a / 1e3, el.e, el.i / c::DEG,
            raan_unw / c::DEG, sc.solar.f107(t));
    if (t - sc.t0 >= day * c::DAY - 1e-6) {
      add_day(acc.mean(day));
      acc = DayAccumulator{};
      ++day;
    }
    if (alt < sc.reentry_altitude) {
      res.reentered = true;
      res.end_time = t;
      return false;
    }
    if (cancel && cancel->load(std::memory_order_relaxed)) {
      res.cancelled = true;
      res.end_time = t;
      return false;
    }
    return true;
  };

  double h = 30.0;
  double t = sc.t0;
  for (long k = 1; t < t_end; ++k) {
    const double t1 = std::min(sc.t0 + k * sc.snapshot_interval, t_end);
    t = dop853_integrate(f, t, y, t1, sc.rtol, h, cb, res.stats);
    res.snapshots.push_back({t, state_of(y)});
    if (res.stats.stopped) break;
    if (progress) progress((t - sc.t0) / t_span, t);
  }
  if (res.reentered && progress) progress((t - sc.t0) / t_span, t);
  if (!res.stats.stopped) res.end_time = t;
  if (acc.w > 0) add_day(acc.mean(day));
  return res;
}

}  // namespace fts
