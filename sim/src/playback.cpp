#include "fts/sim/playback.hpp"

#include <algorithm>
#include <cmath>
#include <string_view>

#include "fts/constants.hpp"

namespace fts::sim {

namespace {

// Last index whose time is <= t (0 when t is before the first or v is empty).
template <class T, class TimeOf>
std::size_t index_at(const std::vector<T>& v, double t, TimeOf time_of) {
  const auto it = std::upper_bound(v.begin(), v.end(), t, [&](double x, const T& e) { return x < time_of(e); });
  return it == v.begin() ? 0 : static_cast<std::size_t>(it - v.begin()) - 1;
}

// Stumpff functions C(z), S(z) of the universal-variable Kepler equation (series near z = 0).
double stumpff_c(double z) {
  if (z > 1e-6) return (1 - std::cos(std::sqrt(z))) / z;
  if (z < -1e-6) return (std::cosh(std::sqrt(-z)) - 1) / -z;
  return 1.0 / 2 - z / 24 + z * z / 720;
}

double stumpff_s(double z) {
  if (z > 1e-6) {
    const double s = std::sqrt(z);
    return (s - std::sin(s)) / (s * s * s);
  }
  if (z < -1e-6) {
    const double s = std::sqrt(-z);
    return (std::sinh(s) - s) / (s * s * s);
  }
  return 1.0 / 6 - z / 120 + z * z / 5040;
}

}  // namespace

Timeline make_timeline(const MissionResult& r) {
  Timeline tl;
  tl.t_launch = r.ascent.empty() ? 0.0 : r.ascent.front().t;
  tl.t_sep = std::max(tl.t_launch, r.ascent.empty() ? r.insertion.sep_time : r.ascent.back().t);
  tl.t_end = tl.t_sep;
  if (!r.orbit.snapshots.empty()) tl.t_end = std::max({tl.t_sep, r.orbit.end_time, r.orbit.snapshots.back().t});
  return tl;
}

Phase phase_at(const Timeline& tl, double t) {
  return t >= tl.t_sep && tl.t_end > tl.t_sep ? Phase::Orbit : Phase::Ascent;
}

void PlaybackClock::set_speed_ascent(double x) {
  if (x > 0) ascent_x_ = x;
}

void PlaybackClock::set_speed_orbit_days_per_s(double d) {
  if (d > 0) orbit_days_ = d;
}

void PlaybackClock::tick(double wall_dt) {
  if (paused || !(wall_dt > 0)) return;
  double wall = wall_dt;
  if (t_ < tl_.t_sep) {
    const double to_sep = (tl_.t_sep - t_) / ascent_x_;  // wall seconds to the separation
    if (wall < to_sep) {
      t_ += wall * ascent_x_;
      wall = 0;
    } else {
      t_ = tl_.t_sep;
      wall -= to_sep;
    }
  }
  if (wall > 0) t_ += wall * orbit_days_ * c::DAY;
  if (t_ >= tl_.t_end) {
    t_ = tl_.t_end;
    paused = true;
  }
}

void PlaybackClock::seek(double t) {
  if (std::isfinite(t)) t_ = std::clamp(t, tl_.t_launch, tl_.t_end);
}

double bar_fraction(const Timeline& tl, double t) {
  const double ascent = tl.t_sep - tl.t_launch, orbit = tl.t_end - tl.t_sep;
  const double share = orbit > 0 ? (ascent > 0 ? kAscentBarShare : 0.0) : 1.0;
  if (t < tl.t_sep) return ascent > 0 ? share * std::max(0.0, t - tl.t_launch) / ascent : 0.0;
  if (!(orbit > 0)) return 1.0;
  return share + (1 - share) * std::min(1.0, (t - tl.t_sep) / orbit);
}

double bar_time(const Timeline& tl, double fraction) {
  const double ascent = tl.t_sep - tl.t_launch, orbit = tl.t_end - tl.t_sep;
  const double share = orbit > 0 ? (ascent > 0 ? kAscentBarShare : 0.0) : 1.0;
  const double f = std::clamp(fraction, 0.0, 1.0);
  if (f < share) return tl.t_launch + ascent * f / share;
  if (!(orbit > 0)) return tl.t_sep;
  return std::min(tl.t_end, tl.t_sep + orbit * (f - share) / (1 - share));
}

std::vector<TimeMark> time_marks(const MissionResult& r) {
  std::vector<TimeMark> out;
  for (const MissionEvent& e : r.events) {
    const std::string_view label = e.label_ko;
    if (label.ends_with("단 정지·분리")) out.push_back({e.t, MarkKind::StageSeparation, e.label_ko});
    else if (label == "위성 분리") out.push_back({e.t, MarkKind::PayloadSeparation, e.label_ko});
    else if (label == "비행 종료(목표 미달)") out.push_back({e.t, MarkKind::FlightEnd, e.label_ko});
    else if (label == "재진입") out.push_back({e.t, MarkKind::Reentry, e.label_ko});
  }
  std::stable_sort(out.begin(), out.end(), [](const TimeMark& a, const TimeMark& b) { return a.t < b.t; });
  return out;
}

std::size_t find_index(const std::vector<double>& times, double t) {
  return index_at(times, t, [](double x) { return x; });
}

std::size_t find_index(const std::vector<Snapshot>& snapshots, double t) {
  return index_at(snapshots, t, [](const Snapshot& s) { return s.t; });
}

std::size_t find_index(const std::vector<AscentSample>& samples, double t) {
  return index_at(samples, t, [](const AscentSample& a) { return a.t; });
}

std::size_t find_index(const std::vector<DailyMean>& daily, int day) {
  return index_at(daily, static_cast<double>(day), [](const DailyMean& d) { return static_cast<double>(d.day); });
}

AscentPose ascent_pose_at(const std::vector<AscentSample>& samples, double t) {
  if (samples.empty()) return {};
  const std::size_t i = find_index(samples, t);
  const AscentSample& a = samples[i];
  if (i + 1 >= samples.size() || !(t > a.t)) return {a.r, a.v, a.q, a.stage, a.prop_kg};
  const AscentSample& b = samples[i + 1];  // b.t > t > a.t
  const double h = b.t - a.t, s = (t - a.t) / h, s2 = s * s, s3 = s2 * s;
  AscentPose p;
  // cubic Hermite basis and its derivative
  p.r = (2 * s3 - 3 * s2 + 1) * a.r + (s3 - 2 * s2 + s) * h * a.v + (-2 * s3 + 3 * s2) * b.r + (s3 - s2) * h * b.v;
  p.v = ((6 * s2 - 6 * s) * a.r + (-6 * s2 + 6 * s) * b.r) / h + (3 * s2 - 4 * s + 1) * a.v + (3 * s2 - 2 * s) * b.v;
  // shortest way between q and -q, then normalised
  const double sign = a.q.w * b.q.w + a.q.x * b.q.x + a.q.y * b.q.y + a.q.z * b.q.z < 0 ? -1.0 : 1.0;
  p.q = d3::normalized(d3::qadd(d3::qscale(a.q, 1 - s), d3::qscale(b.q, sign * s)));
  p.stage = a.stage;
  p.prop_kg = a.stage == b.stage ? (1 - s) * a.prop_kg + s * b.prop_kg : a.prop_kg;
  return p;
}

State6 kepler_propagate(const State6& s, double dt, double gm) {
  const double r0 = norm(s.r);
  const double sqmu = std::sqrt(gm);
  const double alpha = 2.0 / r0 - dot(s.v, s.v) / gm;  // 1 / a
  if (alpha > 0) dt = std::remainder(dt, 2 * c::PI / (sqmu * alpha * std::sqrt(alpha)));  // within half a period
  if (dt == 0) return s;
  const double rv = dot(s.r, s.v) / sqmu;

  // Newton on the universal Kepler equation (Curtis 3.49) for the universal anomaly x.
  double x = alpha > 0 ? sqmu * alpha * dt : sqmu * dt / r0;
  for (int k = 0; k < 60; ++k) {
    const double x2 = x * x, z = alpha * x2, C = stumpff_c(z), S = stumpff_s(z);
    const double f = rv * x2 * C + (1 - alpha * r0) * x2 * x * S + r0 * x - sqmu * dt;
    const double df = x2 * C + rv * x * (1 - z * S) + r0 * (1 - z * C);  // dF/dx, the radius at x
    const double step = f / df;
    x -= step;
    if (std::fabs(step) <= 1e-12 * (1 + std::fabs(x))) break;
  }

  const double x2 = x * x, z = alpha * x2, C = stumpff_c(z), S = stumpff_s(z);
  const double f = 1 - x2 / r0 * C;
  const double g = dt - x2 * x / sqmu * S;
  const Vec3 r = f * s.r + g * s.v;
  const double rn = norm(r);
  const double fdot = sqmu / (rn * r0) * (z * S - 1) * x;
  const double gdot = 1 - x2 / rn * C;
  return {r, fdot * s.r + gdot * s.v};
}

State6 orbit_state_at(const OrbitResult& o, double t) {
  if (o.snapshots.empty()) return {};
  const double t_first = o.snapshots.front().t;
  const double t_last = std::max(o.end_time, o.snapshots.back().t);
  t = std::clamp(t, t_first, t_last);
  const Snapshot& s = o.snapshots[find_index(o.snapshots, t)];
  return kepler_propagate(s.s, t - s.t, c::GM_EARTH);
}

Vec3 sun_dir_at(const MissionResult& r, double t) {
  const auto& d = r.sun_dir;
  if (d.empty()) return {1, 0, 0};
  const std::size_t i = index_at(d, t, [](const std::pair<double, Vec3>& e) { return e.first; });
  if (i + 1 >= d.size() || !(t > d[i].first)) return d[i].second;
  const double s = (t - d[i].first) / (d[i + 1].first - d[i].first);
  return normalized((1 - s) * d[i].second + s * d[i + 1].second);
}

double earth_angle(const MissionResult& r, double t) { return r.theta0 + c::OMEGA_EARTH * t; }

}  // namespace fts::sim
