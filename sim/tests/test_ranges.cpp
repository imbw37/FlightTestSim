#include <doctest/doctest.h>

#include <atomic>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>

#include "fts/constants.hpp"
#include "fts/sim/mission.hpp"
#include "fts/sim/ranges.hpp"
#include "range_math.hpp"

using namespace fts;
using namespace fts::sim;

namespace {
constexpr double kMu = c::GM_EARTH;
constexpr double kReq = 6378137.0;
const std::string kData = FTS_DATA_DIR;

MissionInputs rocket_b(double payload_kg) {
  MissionInputs in;
  in.rocket = RocketId::B;
  in.payload_kg = payload_kg;
  in.alt_km = 400;
  return in;
}

MissionInputs gto() {  // B 1,500 kg, 250 x 35,786 km (design 8.1 defaults for B with an ellipse)
  MissionInputs in = rocket_b(1500);
  in.kind = TargetKind::Elliptical;
  in.perigee_km = 250;
  in.apogee_km = 35786;
  return in;
}
}  // namespace

TEST_CASE("range model matches the Hohmann transfer") {
  // Circular orbit at 300 km, horizontal velocity: dv1 + dv2 is the Hohmann transfer.
  const double r1 = kReq + 300e3, r2 = kReq + 800e3;
  const Vec3 r{r1, 0, 0}, v{0, std::sqrt(kMu / r1), 0};
  const double h1 = std::sqrt(kMu / r1) * (std::sqrt(2 * r2 / (r1 + r2)) - 1);
  const double h2 = std::sqrt(kMu / r2) * (1 - std::sqrt(2 * r1 / (r1 + r2)));
  CHECK(range_math::dv_raise_apogee(r, v, r2) == doctest::Approx(h1).epsilon(1e-9));
  CHECK(range_math::dv_circularize(r, v, r2) == doctest::Approx(h2).epsilon(1e-9));
  CHECK(range_math::apogee_radius(r, v) == doctest::Approx(r1));
  // apogee already at or above the target: no first impulse
  CHECK(range_math::dv_raise_apogee(r, v, r1 - 1e3) == 0.0);

  // the largest targets for a budget equal to the transfer cost are the transfer's targets
  CHECK(range_math::max_circular_altitude(r, v, h1 + h2, 50000e3) / 1e3 == doctest::Approx(800.0).epsilon(1e-6));
  CHECK(range_math::max_apogee_altitude(r, v, h1, 100000e3) / 1e3 == doctest::Approx(800.0).epsilon(1e-6));
  // capped when the budget reaches beyond the cap; NaN when no circular orbit is affordable
  CHECK(range_math::max_apogee_altitude(r, v, 5000, 100000e3) == 100000e3);
  CHECK(std::isnan(range_math::max_circular_altitude(r, v * 0.5, 100, 50000e3)));
}

TEST_CASE("range model keeps the flight-path angle") {
  // Climbing sub-orbital state (A-like last-stage ignition): 93 km, 3 km/s, 33 deg.
  const double r0 = kReq + 93e3, g = 33 * c::DEG, s = 3000;
  const Vec3 r{r0, 0, 0}, v{s * std::sin(g), s * std::cos(g), 0};
  const double r_t = kReq + 500e3;
  const double dv1 = range_math::dv_raise_apogee(r, v, r_t);
  CHECK(dv1 > 0);
  const Vec3 v1 = normalized(v) * (s + dv1);
  CHECK(range_math::apogee_radius(r, v1) == doctest::Approx(r_t).epsilon(1e-9));
  // dv2: from the apogee speed (angular momentum / r_t) to the circular speed
  CHECK(range_math::dv_circularize(r, v, r_t) ==
        doctest::Approx(std::sqrt(kMu / r_t) - norm(cross(r, v1)) / r_t).epsilon(1e-9));
  // the largest circular altitude spends exactly the budget
  const double budget = 5600;  // cost 5,354 m/s at 300 km, 5,540 m/s at 500 km
  const double h = range_math::max_circular_altitude(r, v, budget, 50000e3);
  REQUIRE(std::isfinite(h));
  CHECK(range_math::dv_raise_apogee(r, v, kReq + h) + range_math::dv_circularize(r, v, kReq + h) ==
        doctest::Approx(budget).epsilon(1e-6));
  CHECK(range_math::dv_raise_apogee(r, v, kReq + h + 1e3) + range_math::dv_circularize(r, v, kReq + h + 1e3) >
        budget);
}

TEST_CASE("finite first burn follows the rocket equation and two-body timing") {
  // Circular orbit at 300 km: burning along v from the perigee raises the apogee, keeps the
  // perigee, and uses propellant at the rocket equation's rate.
  const double r1 = kReq + 300e3;
  const Vec3 r{r1, 0, 0}, v{0, std::sqrt(kMu / r1), 0};
  const range_math::Engine eng{80e3, 345 * c::G0};
  const auto trace = range_math::first_burn(r, v, 8000, 2000, eng, kReq + 40000e3);
  REQUIRE(trace.size() > 10);
  const range_math::BurnSample& end = trace.back();
  CHECK(end.mass >= 2000 - 1e-9);
  CHECK(end.t == doctest::Approx((8000 - end.mass) / eng.mdot()).epsilon(1e-9));
  CHECK(range_math::apogee_radius(end.r, end.v) >= kReq + 40000e3);
  CHECK(range_math::perigee_radius(end.r, end.v) > r1 - 20e3);  // a short burn about the perigee
  for (size_t i = 1; i < trace.size(); ++i) {
    if (!(range_math::apogee_radius(trace[i].r, trace[i].v) > range_math::apogee_radius(trace[i - 1].r, trace[i - 1].v))) {
      FAIL_CHECK("apogee not increasing at " << i);
      break;
    }
  }
  // two-body time to apogee: half a period from the perigee, 0 at the apogee
  const Vec3 vp{0, 1.1 * std::sqrt(kMu / r1), 0};
  const double a = 1.0 / (2.0 / r1 - dot(vp, vp) / kMu);
  CHECK(range_math::time_to_apogee(r, vp) == doctest::Approx(c::PI * std::sqrt(a * a * a / kMu)).epsilon(1e-9));
  const Vec3 va{0, 0.9 * std::sqrt(kMu / r1), 0};  // below circular speed: at the apogee
  CHECK(range_math::time_to_apogee(r, va) == doctest::Approx(0.0).epsilon(1e-9));
  // elliptical fuel limit: the apogee where the burn has spent the budget
  const size_t k = trace.size() / 2;
  const double spent = eng.ve * std::log(8000 / trace[k].mass);
  CHECK(range_math::max_apogee_by_fuel(trace, 8000, eng, spent) ==
        doctest::Approx(range_math::apogee_radius(trace[k].r, trace[k].v) - kReq).epsilon(1e-6));
  CHECK(range_math::max_apogee_by_fuel(trace, 8000, eng, 1e9) ==  // budget beyond the trace: its end
        doctest::Approx(range_math::apogee_radius(end.r, end.v) - kReq));
  // predicted separation: ignition time + burn time + coast + half the circularisation burn
  const range_math::BurnSample s0{0, 8000, r, vp};
  const double ra = range_math::apogee_radius(r, vp);
  const double dv2 = std::sqrt(kMu / ra) - norm(cross(r, vp)) / ra;
  CHECK(range_math::predicted_separation(100, s0, eng) ==
        doctest::Approx(100 + range_math::time_to_apogee(r, vp) + 0.5 * 8000 * (1 - std::exp(-dv2 / eng.ve)) / eng.mdot()));
}

TEST_CASE("table covers defaults") {
  const std::optional<TargetRange> a = circular_range(RocketId::A, 300);
  REQUIRE(a);
  MESSAGE("A 300 kg circular " << a->alt_min_km << " .. " << a->alt_max_km << " km");
  CHECK_FALSE(a->empty());
  CHECK(a->alt_min_km < 500);
  CHECK(a->alt_max_km > 500);
  CHECK(a->payload_min_kg == 100);
  CHECK(a->payload_max_kg == 600);

  const std::optional<TargetRange> b = circular_range(RocketId::B, 5000);
  REQUIRE(b);
  MESSAGE("B 5,000 kg circular " << b->alt_min_km << " .. " << b->alt_max_km << " km");
  CHECK(b->alt_min_km < 400);
  CHECK(b->alt_max_km > 400);
  CHECK(b->payload_min_kg == 1000);
  CHECK(b->payload_max_kg == 6000);

  const std::optional<ApogeeRange> g = apogee_range(RocketId::B, 1500);
  REQUIRE(g);
  MESSAGE("B 1,500 kg apogee " << g->apo_min_km << " .. " << g->apo_max_km << " km");
  CHECK(g->apo_min_km < 35786);
  CHECK(g->apo_max_km > 35786);

  // the defaults pass the whole check
  CHECK(validate_inputs(MissionInputs{}) == "");
  CHECK(validate_inputs(rocket_b(5000)) == "");
  CHECK(validate_inputs(gto()) == "");
}

TEST_CASE("ranges interpolate linearly between grid payloads") {
  for (RocketId id : {RocketId::A, RocketId::B}) {
    const double step = id == RocketId::A ? 100 : 1000;
    for (int k = 1; k < 6; ++k) {
      const double p0 = step * k, p1 = step * (k + 1);
      const auto c0 = circular_range(id, p0), c1 = circular_range(id, p1), cm = circular_range(id, 0.25 * p0 + 0.75 * p1);
      const auto e0 = apogee_range(id, p0), e1 = apogee_range(id, p1), em = apogee_range(id, 0.25 * p0 + 0.75 * p1);
      REQUIRE((c0 && c1 && cm && e0 && e1 && em));
      CHECK(cm->alt_min_km == doctest::Approx(0.25 * c0->alt_min_km + 0.75 * c1->alt_min_km));
      CHECK(cm->alt_max_km == doctest::Approx(0.25 * c0->alt_max_km + 0.75 * c1->alt_max_km));
      CHECK(em->apo_min_km == doctest::Approx(0.25 * e0->apo_min_km + 0.75 * e1->apo_min_km));
      CHECK(em->apo_max_km == doctest::Approx(0.25 * e0->apo_max_km + 0.75 * e1->apo_max_km));
      // heavier payload: the last stage ignites lower and slower, with less dv
      CHECK(c1->alt_min_km < c0->alt_min_km);
      CHECK(e1->apo_max_km <= e0->apo_max_km);
    }
  }
}

TEST_CASE("validate rejects low target") {
  MissionInputs in;  // A 300 kg
  in.alt_km = 200;
  const std::string why = validate_inputs(in);
  MESSAGE(why);
  CHECK_FALSE(why.empty());

  const std::optional<TargetRange> a = circular_range(RocketId::A, 300);
  REQUIRE(a);
  in.alt_km = a->alt_max_km + 10;  // and above the range
  CHECK_FALSE(validate_inputs(in).empty());
  in.alt_km = a->alt_max_km - 10;
  CHECK(validate_inputs(in).empty());

  MissionInputs e = gto();
  const std::optional<ApogeeRange> g = apogee_range(RocketId::B, 1500);
  REQUIRE(g);
  e.apogee_km = g->apo_min_km - 10;
  e.perigee_km = 150;
  CHECK_FALSE(validate_inputs(e).empty());
  e.apogee_km = g->apo_max_km + 10;
  CHECK_FALSE(validate_inputs(e).empty());
}

TEST_CASE("validate rejects inclination below latitude") {
  MissionInputs in;
  in.site_lat_deg = 35;
  in.incl_deg = 30;
  const std::string why = validate_inputs(in);
  MESSAGE(why);
  CHECK_FALSE(why.empty());
  in.incl_deg = 151;  // above 180 - 35
  CHECK_FALSE(validate_inputs(in).empty());
}

TEST_CASE("validate rejects payload outside grid") {
  for (double p : {50.0, 99.0, 601.0, 700.0}) {
    MissionInputs in;
    in.payload_kg = p;
    CAPTURE(p);
    CHECK_FALSE(validate_inputs(in).empty());
    CHECK_FALSE(circular_range(RocketId::A, p));
    CHECK_FALSE(apogee_range(RocketId::A, p));
  }
  for (double p : {500.0, 999.0, 6001.0, 7000.0}) {
    CAPTURE(p);
    const std::string why = validate_inputs(rocket_b(p));
    CHECK_FALSE(why.empty());
    CHECK_FALSE(circular_range(RocketId::B, p));
  }
  MESSAGE(validate_inputs(rocket_b(7000)));
  CHECK_FALSE(circular_range(RocketId::A, std::numeric_limits<double>::quiet_NaN()));
  // grid ends are inside
  CHECK(circular_range(RocketId::A, 100));
  CHECK(circular_range(RocketId::A, 600));
  CHECK(apogee_range(RocketId::B, 1000));
  CHECK(apogee_range(RocketId::B, 6000));
}

TEST_CASE("validate rejects elliptical perigee rules") {
  MissionInputs in = gto();
  in.perigee_km = 140;  // below 150 km
  const std::string low = validate_inputs(in);
  MESSAGE(low);
  CHECK_FALSE(low.empty());
  in.perigee_km = 150;
  CHECK(validate_inputs(in).empty());
  in.perigee_km = in.apogee_km;  // perigee must be below the apogee
  const std::string equal = validate_inputs(in);
  MESSAGE(equal);
  CHECK_FALSE(equal.empty());
  in.perigee_km = in.apogee_km + 100;
  CHECK_FALSE(validate_inputs(in).empty());
}

TEST_CASE("validate rejects empty ranges") {
  // A 600 kg cannot reach a circular orbit with the temporary guidance (estimate).
  const std::optional<TargetRange> heavy = circular_range(RocketId::A, 600);
  REQUIRE(heavy);
  CHECK(heavy->empty());
  MissionInputs in;
  in.payload_kg = 600;
  in.alt_km = 300;
  const std::string why = validate_inputs(in);
  MESSAGE(why);
  CHECK_FALSE(why.empty());

  // A's last stage ignites near 100 km climbing at about 30 deg: an apogee-only cutoff leaves
  // a sub-orbital perigee, so A has no elliptical target at any grid payload.
  for (double p : {100.0, 300.0, 600.0}) {
    CAPTURE(p);
    const std::optional<ApogeeRange> e = apogee_range(RocketId::A, p);
    REQUIRE(e);
    CHECK(e->empty());
  }
  MissionInputs ell;
  ell.kind = TargetKind::Elliptical;  // A 300 kg, 250 x 35,786 km
  const std::string why_ell = validate_inputs(ell);
  MESSAGE(why_ell);
  CHECK_FALSE(why_ell.empty());
}

TEST_CASE("shown bounds and empty() agree with validate_inputs") {
  // One rule everywhere: validate_inputs accepts exactly the inward-rounded (whole km) bounds,
  // and empty() means it answers "갈 수 없습니다" for every target of that kind.
  const auto cannot = [](const std::string& why) { return why.find("갈 수 없습니다") != std::string::npos; };
  struct P {
    RocketId id;
    double kg;
  };
  std::vector<P> payloads;
  for (int k = 1; k <= 6; ++k) payloads.push_back({RocketId::A, 100.0 * k});
  for (int k = 1; k <= 6; ++k) payloads.push_back({RocketId::B, 1000.0 * k});
  for (double kg : {150.0, 250.0, 350.0, 420.0, 450.0, 463.0, 470.0, 550.0})
    payloads.push_back({RocketId::A, kg});
  for (double kg : {1500.0, 2500.0, 3500.0, 4500.0, 5500.0, 5900.0, 5979.0})
    payloads.push_back({RocketId::B, kg});
  for (const P& p : payloads) {
    CAPTURE(p.kg);
    MissionInputs in;
    in.rocket = p.id;
    in.payload_kg = p.kg;
    const std::optional<TargetRange> c = circular_range(p.id, p.kg);
    REQUIRE(c);
    CHECK(c->shown_min_km() == std::ceil(c->alt_min_km));
    CHECK(c->shown_max_km() == std::floor(c->alt_max_km));
    CHECK(c->empty() == !(c->shown_min_km() <= c->shown_max_km()));
    in.kind = TargetKind::Circular;
    if (c->empty()) {
      in.alt_km = 500;
      CHECK(cannot(validate_inputs(in)));
    } else {
      for (double alt : {c->shown_min_km(), c->shown_max_km()}) {
        in.alt_km = alt;
        CHECK(validate_inputs(in) == "");
      }
      for (double alt : {c->shown_min_km() - 1, c->shown_max_km() + 1, c->shown_min_km() - 0.3,
                         c->shown_max_km() + 0.3}) {
        in.alt_km = alt;
        const std::string why = validate_inputs(in);
        CHECK_FALSE(why.empty());
        CHECK_FALSE(cannot(why));
      }
    }
    const std::optional<ApogeeRange> e = apogee_range(p.id, p.kg);
    REQUIRE(e);
    CHECK(e->shown_min_km() == std::ceil(e->apo_min_km));
    CHECK(e->shown_max_km() == std::floor(e->apo_max_km));
    in.kind = TargetKind::Elliptical;
    in.perigee_km = 150;
    if (e->empty()) {
      in.apogee_km = 35786;
      CHECK(cannot(validate_inputs(in)));
    } else {
      for (double apo : {e->shown_min_km(), e->shown_max_km()}) {
        in.apogee_km = apo;
        CHECK(validate_inputs(in) == "");
      }
      for (double apo : {e->shown_min_km() - 1, e->shown_max_km() + 1}) {
        in.apogee_km = apo;
        const std::string why = validate_inputs(in);
        CHECK_FALSE(why.empty());
        CHECK_FALSE(cannot(why));
      }
    }
  }
  // Interpolated ranges narrower than a whole km are empty, as validate_inputs says:
  // A 463 kg 250.2 .. 250.9 km, B 5,979 kg 291.4 .. 291.7 km.
  const std::optional<TargetRange> a463 = circular_range(RocketId::A, 463), b5979 = circular_range(RocketId::B, 5979);
  REQUIRE((a463 && b5979));
  CHECK(a463->alt_min_km <= a463->alt_max_km);
  CHECK(a463->empty());
  CHECK(b5979->alt_min_km <= b5979->alt_max_km);
  CHECK(b5979->empty());
}

TEST_CASE("messages never show a rejected value inside the shown range") {
  const std::optional<TargetRange> a = circular_range(RocketId::A, 300);
  REQUIRE(a);
  MissionInputs in;  // A 300 kg
  in.alt_km = a->shown_max_km() + 0.4;  // 914.4 km: "914 km" would read as inside 281 ~ 914
  std::string why = validate_inputs(in);
  MESSAGE(why);
  CHECK(why.find("914.4 km는") != std::string::npos);
  in.alt_km = a->shown_max_km() + 0.04;
  CHECK(validate_inputs(in).find("914.04 km는") != std::string::npos);
  in.alt_km = a->shown_min_km() - 0.3;  // 280.7 km against a shown minimum of 281
  CHECK(validate_inputs(in).find("280.7 km는") != std::string::npos);
  in.alt_km = 200;
  CHECK(validate_inputs(in).find("200 km는") != std::string::npos);

  MissionInputs g = gto();
  const std::optional<ApogeeRange> e = apogee_range(RocketId::B, 1500);
  REQUIRE(e);
  g.apogee_km = e->shown_max_km() + 0.5;
  why = validate_inputs(g);
  MESSAGE(why);
  CHECK(why.find(".5 km는") != std::string::npos);

  MissionInputs heavy;  // payload just above A's grid
  heavy.payload_kg = 600.4;
  why = validate_inputs(heavy);
  MESSAGE(why);
  CHECK(why.find("600.4 kg은") != std::string::npos);
  CHECK(why.find("(100 ~ 600 kg)") != std::string::npos);

  MissionInputs huge;  // no truncation for huge numbers
  huge.payload_kg = 1e300;
  why = validate_inputs(huge);
  MESSAGE(why);
  CHECK(why.find("1e+300 kg은") != std::string::npos);
  CHECK(why.find("밖입니다") != std::string::npos);

  MissionInputs fractional;  // a valid fractional payload is described as entered
  fractional.payload_kg = 300.25;
  fractional.alt_km = 200;
  CHECK(validate_inputs(fractional).find("탑재 300.25 kg") != std::string::npos);
}

TEST_CASE("range line shows the bounds validate_inputs prints") {
  // The setup screen's line and the start-button message print the same shown bounds.
  const auto ends_with = [](const std::string& s, const std::string& tail) {
    return s.size() >= tail.size() && s.compare(s.size() - tail.size(), tail.size(), tail) == 0;
  };
  // "(추정 a ~ b km)" in a validate_inputs message -> "a ~ b km"
  const auto bounds_in = [](const std::string& why) {
    const size_t open = why.find("(추정 "), close = why.find(" km)");
    REQUIRE(open != std::string::npos);
    REQUIRE(close != std::string::npos);
    const size_t from = open + std::string("(추정 ").size();
    return why.substr(from, close - from) + " km";
  };

  MissionInputs a;  // A 300 kg, circular
  const std::optional<TargetRange> c = circular_range(RocketId::A, 300);
  REQUIRE(c);
  a.alt_km = c->shown_max_km() + 1;
  std::string line = reachable_range_text(a);
  CHECK(line.rfind("이 로켓·탑재로 갈 수 있는 고도(추정): ", 0) == 0);
  CHECK(ends_with(line, bounds_in(validate_inputs(a))));

  MissionInputs g = gto();  // B 1,500 kg, elliptical: thousands separators as in the message
  const std::optional<ApogeeRange> e = apogee_range(RocketId::B, 1500);
  REQUIRE(e);
  g.apogee_km = e->shown_max_km() + 1;
  line = reachable_range_text(g);
  CHECK(line.rfind("이 로켓·탑재로 갈 수 있는 원지점 고도(추정): ", 0) == 0);
  CHECK(ends_with(line, bounds_in(validate_inputs(g))));
  CHECK(line.find(',') != std::string::npos);

  MissionInputs interpolated = rocket_b(2500);  // between grid payloads
  const std::optional<TargetRange> ci = circular_range(RocketId::B, 2500);
  REQUIRE(ci);
  interpolated.alt_km = ci->shown_min_km() - 1;
  CHECK(ends_with(reachable_range_text(interpolated), bounds_in(validate_inputs(interpolated))));

  // No reachable target of the kind: words instead of numbers.
  MissionInputs ell;  // A has no elliptical target at any payload
  ell.kind = TargetKind::Elliptical;
  CHECK(reachable_range_text(ell) == "이 로켓·탑재로는 타원 목표에 갈 수 없습니다(추정)");
  MissionInputs heavy;
  heavy.payload_kg = 600;  // A 600 kg: no circular target
  CHECK(reachable_range_text(heavy) == "이 로켓·탑재로는 원궤도 목표에 갈 수 없습니다(추정)");

  // Payload outside the grid (or not a number): the grid.
  heavy.payload_kg = 700;
  CHECK(reachable_range_text(heavy) == "탑재 질량 범위: 100 ~ 600 kg");
  MissionInputs light = rocket_b(500);
  light.kind = TargetKind::Elliptical;
  CHECK(reachable_range_text(light) == "탑재 질량 범위: 1,000 ~ 6,000 kg");
  light.payload_kg = std::numeric_limits<double>::quiet_NaN();
  CHECK(reachable_range_text(light) == "탑재 질량 범위: 1,000 ~ 6,000 kg");
}

TEST_CASE("validate includes the basic mission checks") {
  MissionInputs in;
  in.month = 2;
  in.day = 30;
  CHECK_FALSE(validate_inputs(in).empty());
  MissionInputs nan_alt;
  nan_alt.alt_km = std::numeric_limits<double>::quiet_NaN();
  CHECK_FALSE(validate_inputs(nan_alt).empty());
  MissionInputs days;
  days.orbit_days = 0;
  CHECK_FALSE(validate_inputs(days).empty());
}

TEST_SUITE("slow") {
  TEST_CASE("range edge flies") {
    // A 300 kg, 10 km inside each limit of its circular range (6DOF, temporary guidance)
    const std::optional<TargetRange> a = circular_range(RocketId::A, 300);
    REQUIRE(a);
    for (double alt : {a->alt_max_km - 10, a->alt_min_km + 10}) {
      MissionInputs in;  // A 300 kg
      in.alt_km = alt;
      in.orbit_days = 1;
      CAPTURE(alt);
      REQUIRE(validate_inputs(in).empty());
      MissionProgress p;
      std::atomic<bool> cancel{false};
      const MissionResult r = run_mission(in, kData, p, cancel);
      REQUIRE(r.error_ko.empty());
      const InsertionSummary& ins = r.insertion;
      MESSAGE("A 300 kg, target " << in.alt_km << " km (range " << a->alt_min_km << " .. " << a->alt_max_km
                                  << "): perigee " << ins.perigee_km << " km, apogee " << ins.apogee_km
                                  << " km, inclination " << ins.incl_deg << " deg, propellant left "
                                  << r.ascent.back().prop_kg << " kg, separation t " << ins.sep_time << " s");
      CHECK(ins.reached_orbit);
      CHECK(ins.target_met);
    }
  }

  TEST_CASE("mission B GTO default reaches orbit") {
    MissionInputs in = gto();
    in.orbit_days = 1;
    REQUIRE(validate_inputs(in).empty());
    MissionProgress p;
    std::atomic<bool> cancel{false};
    const MissionResult r = run_mission(in, kData, p, cancel);
    REQUIRE(r.error_ko.empty());
    const InsertionSummary& ins = r.insertion;
    MESSAGE("B 1,500 kg, 250 x 35,786 km: perigee " << ins.perigee_km << " km, apogee " << ins.apogee_km
                                                    << " km, inclination " << ins.incl_deg
                                                    << " deg, separation t " << ins.sep_time
                                                    << " s, propellant left " << r.ascent.back().prop_kg << " kg");
    CHECK(ins.reached_orbit);
    CHECK(ins.target_met);
    CHECK(std::fabs(ins.incl_deg - in.incl_deg) <= 0.3);
    CHECK_FALSE(r.orbit.reentered);
  }
}
