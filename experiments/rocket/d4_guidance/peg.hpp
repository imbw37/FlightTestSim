#pragma once
// Multi-phase Powered Explicit Guidance in the UPFG form (SPEC 5.2, 5.3; REFERENCES R§1.1,
// R§1.5, R§1.6). One call = up to max_iter passes of the cycle of R§1.6 steps 2-9:
//   t_go from the phase list -> thrust integrals -> lambda = unit(v_go), r_go, lambda-dot
//   -> steering i_F, rotating-thrust correction (v_thrust, r_thrust, v_bias, r_bias)
//   -> gravity of the equivalent coast arc (Kepler "K" or numerical J2 "N")
//   -> predicted cutoff r_p, desired r_d, v_d -> v_go' = v_d - v - v_grav + v_bias,
//      v_go <- v_go + alpha_c (v_go' - v_go).
// Two terminal forms:
//   Standard     : radius r_d, speed v_d, flight-path angle gamma_d, plane normal (-i_y);
//                  downrange free (UPFG standard ascent mode).
//   VelocityOnly : no position condition (lambda-dot = 0, thrust along v_go); speed
//                  sqrt(mu (2/r - 1/a*)) at the predicted cutoff radius, gamma_d, plane (SPEC 5.3,
//                  second burn).
// Between calls the thrust direction is i_F(t) = unit[lambda + lambda-dot (t - t_lambda)],
// t_lambda = t_call + J/L.
#include <vector>

#include "orbit.hpp"
#include "thrust_integrals.hpp"

namespace fts::d4 {

enum class GravityPrediction { Kepler = 0, NumericJ2 = 1 };
enum class PegForm { Standard = 0, VelocityOnly = 1 };

struct PegTarget {
  PegForm form = PegForm::Standard;
  double r_d = 0;      // Standard: cutoff radius [m]
  double v_d = 0;      // Standard: cutoff speed [m/s]
  double gamma_d = 0;  // flight-path angle [rad]
  double a_star = 0;   // VelocityOnly: semi-major axis of the target [m]
  Vec3 i_y;            // unit vector opposite to the target angular momentum
};

struct PegSettings {
  double alpha_c = 1.0;  // corrector gain (Shuttle 1)
  GravityPrediction gravity = GravityPrediction::Kepler;
  double j2 = 1.0826267e-3, re_j2 = 6378136.3;  // prediction "N"
  double j2_max_step = 30.0;                    // [s], at least 4 steps
  // convergence of a call (SPEC 5.2, S6): rho <= max(abs, rel |v_go|) and |dt_go| <= tgo_tol
  double tol_abs = 0.01, tol_rel = 1e-5, tol_tgo = 0.01;
  // convergence failure (SPEC 5.2, 10.2): rho > max(fail_abs, fail_rel |v_go|) or not finite
  double fail_abs = 1.0, fail_rel = 1e-3;
};

struct PegCall {
  double t = 0;
  int iterations = 0;
  double rho = 0;        // |v_go' - v_go| of the last pass
  double vgo = 0;        // |v_go| after the call
  double tgo = 0;
  double dtgo = 0;       // t_go change in the last pass
  bool converged = false, failed = false;
  double lambda_dot = 0; // |lambda-dot| [1/s]
  int final_stage = -1;  // stage of the final (open-length) burn phase used
  int first_pass_final_stage = -1;  // the same in the first pass of the call
  bool held = false;     // the reduction flipped twice: the reduced list was held for the call
  // filled by the guidance (bookkeeping)
  int stage = -1;        // bottom stage at the call
  bool burning = false;  // engine on at the call
};

class Peg {
 public:
  explicit Peg(const PegSettings& s = {}) : s_(s) {}
  void reset() { init_ = false; }
  bool initialized() const { return init_; }

  // One call at time t with the true state. phases: the last element is the open-length final
  // burn (its length is ignored). dv_sensed: non-gravitational velocity gained since the last
  // call (ignored on the first call).
  // Every pass starts again from all phases (a stage reduction is decided per pass, SPEC 5.2
  // revision 1); the call's result is that of its last pass.
  PegCall call(double t, const Vec3& r, const Vec3& v, const std::vector<Phase>& phases, const PegTarget& tg,
               int max_iter, const Vec3& dv_sensed);

  Vec3 direction(double t) const;  // i_F(t)
  const Vec3& lambda() const { return lambda_; }
  const Vec3& lambda_dot() const { return lambda_dot_; }
  double t_lambda() const { return t_lambda_; }
  double tgo() const { return tgo_; }
  const Vec3& vgo() const { return vgo_; }
  const Vec3& r_predicted() const { return rp_; }  // predicted cutoff position of the last pass
  const PegSettings& settings() const { return s_; }
  void set_settings(const PegSettings& s) { s_ = s; }

 private:
  bool gravity_arc(const Vec3& r, const Vec3& v, double tgo, Vec3* rc2, Vec3* vc2) const;

  PegSettings s_;
  bool init_ = false;
  Vec3 vgo_, rgrav_, rbias_, rd_, rp_;
  Vec3 lambda_, lambda_dot_;
  double t_lambda_ = 0, tgo_ = 0, tgo_prev_ = 1.0, t_call_ = 0;
};

}  // namespace fts::d4
