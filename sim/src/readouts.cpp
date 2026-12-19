#include "fts/sim/readouts.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "fts/constants.hpp"
#include "fts/elements.hpp"
#include "fts/sim/playback.hpp"

namespace fts::sim {

namespace {

// t clamped to [lo, hi]; a non-finite t gives lo.
double clamp_time(double t, double lo, double hi) {
  if (!(t >= lo)) return lo;  // also NaN
  return std::min(t, hi);
}

// Two-body perigee/apogee altitudes, inclination and RAAN of the state into o. Bound orbits
// through rv_to_elements; an unbound conic (rv_to_elements is for e < 1) from its angular
// momentum and energy, apogee +inf.
void set_elements(OrbitReadout& o, const State6& s) {
  const double mu = c::GM_EARTH;
  const double energy = 0.5 * dot(s.v, s.v) - mu / norm(s.r);
  if (energy < 0) {
    const Elements el = rv_to_elements(s, mu);
    o.perigee_km = (el.a * (1 - el.e) - c::WGS84_A) / 1e3;
    o.apogee_km = (el.a * (1 + el.e) - c::WGS84_A) / 1e3;
    o.incl_deg = el.i / c::DEG;
    o.raan_deg = el.raan / c::DEG;
    return;
  }
  const Vec3 h = cross(s.r, s.v);
  const double hh = dot(h, h), hn = std::sqrt(hh);
  const double e = std::sqrt(1.0 + 2.0 * energy * hh / (mu * mu));
  o.perigee_km = (hh / (mu * (1.0 + e)) - c::WGS84_A) / 1e3;
  o.apogee_km = std::numeric_limits<double>::infinity();
  o.incl_deg = std::acos(std::clamp(h.z / hn, -1.0, 1.0)) / c::DEG;
  // ascending node along z x h = (-h.y, h.x, 0); 0 for an equatorial orbit (rv_to_elements)
  const double raan = std::hypot(h.x, h.y) < 1e-12 * hn ? 0.0 : std::atan2(h.x, -h.y);
  o.raan_deg = (raan < 0 ? raan + 2 * c::PI : raan) / c::DEG;
}

}  // namespace

FlightReadout ascent_readout(const MissionResult& r, double t) {
  const std::vector<AscentSample>& s = r.ascent;
  if (s.empty()) return {};
  t = clamp_time(t, s.front().t, s.back().t);
  const std::size_t i = find_index(s, t);
  const AscentSample& a = s[i];
  const bool between = i + 1 < s.size() && t > a.t;
  const AscentSample& b = between ? s[i + 1] : a;
  const double f = between ? (t - a.t) / (b.t - a.t) : 0.0;
  const auto lerp = [f](float x, float y) { return (1 - f) * x + f * y; };
  FlightReadout out;
  out.t_flight = t - s.front().t;
  out.alt_km = lerp(a.alt_km, b.alt_km);
  out.speed = lerp(a.speed, b.speed);
  out.mach = lerp(a.mach, b.mach);
  out.q_kpa = lerp(a.q_kpa, b.q_kpa);
  // not across an engine cutoff or ignition (thrust on at one sample only): the earlier sample
  out.accel_g = (a.accel_g > 0) == (b.accel_g > 0) ? lerp(a.accel_g, b.accel_g) : a.accel_g;
  // no value (NaN) after the fairing separation; not across it: the earlier sample
  const bool no_angle = std::isnan(a.alpha_deg) || std::isnan(b.alpha_deg);
  out.alpha_deg = no_angle ? a.alpha_deg : lerp(a.alpha_deg, b.alpha_deg);
  out.gimbal_deg = lerp(a.gimbal_deg, b.gimbal_deg);
  out.prop_kg = a.stage == b.stage ? lerp(a.prop_kg, b.prop_kg) : a.prop_kg;
  out.stage = a.stage;
  return out;
}

OrbitReadout orbit_readout(const MissionResult& r, double t) {
  const Timeline tl = make_timeline(r);
  const OrbitResult& orbit = r.orbit;
  OrbitReadout out;
  t = clamp_time(t, tl.t_sep, tl.t_end);
  out.days = (t - tl.t_sep) / c::DAY;

  const int day = static_cast<int>(std::floor(out.days)) + 1;
  if (!orbit.daily.empty()) {
    const DailyMean& d = orbit.daily[find_index(orbit.daily, day)];
    if (d.day <= day) {
      out.has_daily = true;
      out.day = d.day;
      out.mean_alt_km = d.mean_alt_km;
      out.f107 = d.f107;
    }
  }

  if (!orbit.snapshots.empty()) set_elements(out, orbit_state_at(orbit, t));

  out.reentered = orbit.reentered;
  if (orbit.reentered) out.reentry_day = std::max(0.0, orbit.end_time - tl.t_sep) / c::DAY;
  return out;
}

double daily_mean_x(int day, double days) {
  const double start = day - 1.0;
  return start + 0.5 * std::clamp(days - start, 0.0, 1.0);
}

int highlighted_event(const std::vector<MissionEvent>& events, double t, int clicked) {
  const int n = static_cast<int>(events.size());
  if (clicked >= 0 && clicked < n && events[clicked].t == t) return clicked;
  int latest = -1;
  for (int i = 0; i < n && events[i].t <= t; ++i) latest = i;
  return latest;
}

}  // namespace fts::sim
