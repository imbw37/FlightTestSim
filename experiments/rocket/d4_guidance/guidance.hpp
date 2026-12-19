#pragma once
// Guidance shared by the 3DOF planner and the 6DOF flight (SPEC 2, 5, 6, 7.2):
//   - mission and mode (one burn / two burns, SPEC 2.2), terminal values (SPEC 5.3)
//   - PEG start (pre-iteration during the coast before the start stage, q_PEG), calls every
//     T_g, steering freeze at t_go < T_freeze, convergence flags
//   - engine cutoff by a state condition f(r, v) crossing its target (SPEC 6.1): the caller
//     integrates, the guidance says when the condition is armed and what f is
//   - after the first cutoff of a two-burn mission: coast prediction with the planner's model
//     (DOP853), apogee, second-burn delta-v, ignition time t_apo - t_b2/2, pre-ignition PEG
//     solution (velocity-only form) and the attitude for the coast (SPEC 6.2)
// The caller supplies the state (true navigation) at every control frame / integration step
// and integrates the vehicle; before the PEG starts the caller supplies the atmospheric
// command itself (planner law or attitude-program table).
#include <array>
#include <string>
#include <vector>

#include "environment.hpp"
#include "peg.hpp"
#include "mass_model.hpp"

namespace fts::d4 {

using fts::d3::kMaxStages;
using fts::d3::PropArray;

struct Target {
  bool elliptic = false;
  double h_c = 0;            // circular altitude [m]
  double h_p = 0, h_a = 0;   // elliptic perigee / apogee altitude [m]
  double inc = 0;            // [rad]
  double a_star() const;
  double e_star() const;
  double h_lo() const { return elliptic ? h_p : h_c; }
  double r_a_target() const { return kRref + (elliptic ? h_a : h_c); }
};

struct GuidanceConfig {
  Target target;
  double h1 = 200e3;       // perigee altitude of the transfer ellipse (SPEC 2.2) [m]
  double h_dir = 250e3;    // direct-insertion limit (SPEC 2.2, 9.3) [m]
  double apogee_bias = 0;  // delta r_a (SPEC 6.2) [m]
  double q_peg = 1000.0;   // [Pa]
  double t_g = 1.0;        // guidance period [s]
  int n_it = 10;           // passes per call
  int n_pre = 100;         // passes of the pre-iteration (S6)
  double t_freeze = 5.0;   // [s]
  int peg_start_stage = 1; // stage index whose ignition starts the PEG (stage 2)
  bool fairing_known = false;
  double t_fairing_plan = -1;  // planned fairing separation time (fairing_known)
  double cutoff_tol = 0.1;     // |f - target| at the cutoff [m] (S8)
  double stage_coast = 2.0;    // [s]
  PegSettings peg;
  double coast_rtol = 1e-13;   // DOP853 of the coast prediction (plan-1 default)
  // Commanded attitude of the 6DOF flight during the coast before the re-ignition (the planner
  // jumps over the coast and restarts its command at the second burn's direction).
  // < 0: the second burn's direction from the first cutoff on (SPEC 6.2 as first written: a
  // turn of up to ~170 deg right after the cutoff, then an inertial hold).
  // >= 0: the nose follows the inertial velocity (it turns at the orbital rate) until
  // coast_align seconds before the predicted re-ignition, then the second burn's direction
  // (decision 0007 section 2.6 as amended; sources: REFERENCES.md 2.4).
  double coast_align = -1;     // [s]
};

// Navigation input (true state, S7).
struct Nav {
  double t = 0;
  Vec3 r, v;
  double mass = 0;
  int stage = 0;               // bottom (burning / next) stage
  bool fairing = true;
  bool engine_on = false;
  bool stage_coast = false;    // in the coast between stages
  double coast_end = 0;        // end of that coast
  PropArray prop{};
  double q_inf = 0;
};

enum class GuidePhase { Waiting, PreIterated, Burn1, Frozen1, Coast, Burn2, Frozen2, Done };
const char* phase_name(GuidePhase p);

struct GuidanceStats {
  int calls = 0, flags = 0, failures = 0;   // flags: unconverged calls; failures: SPEC 10.2 (before freeze)
  double max_rho = 0, max_rho_flag = 0;     // largest rho over calls; over flagged calls
  int pre_iterations = 0;                   // passes of the first pre-iteration
  bool pre_converged = false;
  double t_start = -1, q_start = 0, alt_start = 0;  // PEG activation
  double t_freeze1 = -1, tgo_freeze1 = 0;  // tgo: predicted cutoff time of the last call - t at the freeze
  double t_freeze2 = -1, tgo_freeze2 = -1;
  double t_cut_pred_first = -1;    // predicted cutoff time of the first converged solution
  double t_cut_pred_min = 1e300, t_cut_pred_max = -1e300;  // after the start, burn 1
  double t_cut1 = -1, t_cut2 = -1;
  double max_cmd_rate = 0;          // largest |d i_F/dt| between calls, burn 1 [rad/s]
  double max_tgo_increase = 0;      // t_go going backwards between calls [s]
  // second burn
  double t_apo_pred = -1, dv2 = 0, tb2 = 0, t_ig = -1, r_apo_pred = 0;
  int pre2_iterations = 0;
  bool pre2_converged = false;
  bool cutoff_late = false;         // f already past its target when the check was armed
  bool monotonic = true;            // f increased in every armed step (SPEC 6.1, literal)
  int decreases = 0;                // armed steps in which f decreased
  double t_last_decrease = -1;      // start of the last such step
  double f_last_decrease = 0;       // f at that step start [m]
  int reductions = 0;               // stage reductions (R§1.3 (e))
  int calls_reduced = 0;            // calls whose last pass dropped the final stage(s)
  int calls_held = 0;               // calls in which the reduced list was held (flipped twice)
  int cut_stage1 = -1;              // stage cut at the first cutoff
  double t_armed1 = -1;             // first-burn cutoff condition armed
  bool coast_ok = true;             // apogee found
  std::vector<PegCall> log;         // every call
  std::vector<std::string> notes;
  // SPEC 10.2 (revision 1): a PEG convergence failure (incl. the end of a pre-iteration), f
  // decreasing while armed, a late cutoff, no apogee
  bool failed() const { return failures > 0 || !monotonic || cutoff_late || !coast_ok; }
};

class Guidance {
 public:
  Guidance(const GuidanceConfig& c, const fts::d3::VehicleSpec& v, const Environment& env);

  bool two_burn() const { return two_burn_; }
  // First-burn terminal values (SPEC 5.3): radius, speed (gamma 0).
  double r_d1() const { return r_d1_; }
  double v_d1() const { return v_d1_; }
  // Target of the cutoff condition and its value (f - target), SPEC 5.3 / 6.1.
  double cutoff_value(const Vec3& r, const Vec3& v) const;
  // Cutoff check at a frame / step start (SPEC 6.1 revision 1): 0 not armed, 1 armed,
  // 2 armed now with f already at or past the target ("cutoff late": cut here, a failure).
  // The first burn of two is armed only with a > |r|.
  int cutoff_state(const Nav& n);
  // Called by the integrator after every armed step with the f values at both ends.
  void note_cutoff_step(double f0, double f1, double t = 0);

  // Per frame / step, with the state at its start. Runs the PEG calls that are due.
  void update(const Nav& n);
  bool peg_active() const;     // the command comes from the guidance (PEG or coast attitude)
  Vec3 direction(double t) const;
  double next_event_time() const;  // next PEG call (for the planner's step boundaries), 1e300 if none

  // The caller has cut the engine by the condition (state n after the cutoff, after a stage
  // separation if the cut stage was not the last). Returns the re-ignition time, or -1 when the
  // flight ends here.
  double after_cutoff(const Nav& n);
  // Predicted state at the re-ignition (planner: start of the second burn).
  const Vec3& r_ig() const { return r_ig_; }
  const Vec3& v_ig() const { return v_ig_; }

  GuidePhase phase() const { return phase_; }
  int final_stage() const { return final_stage_; }
  int peg_final_stage() const { return peg_final_; }
  const GuidanceStats& stats() const { return st_; }
  const GuidanceConfig& config() const { return c_; }
  const Peg& peg() const { return peg_; }
  Vec3 gravity(double t, const Vec3& r) const { return env_->gravity(t, r); }

  // Phase list of the first burn for a navigation state (tests).
  std::vector<Phase> phase_list(const Nav& n) const { return phases_burn1(n); }

  // Coast propagation with the planner's model (gravity only: no aerodynamics after the
  // fairing, SPEC 3.2), DOP853. Propagates (t, r, v) to t1.
  void propagate(double t0, Vec3* r, Vec3* v, double t1) const;
  // Apogee after t0 (r.v crossing from + to -, searched after a quarter period).
  bool find_apogee(double t0, const Vec3& r0, const Vec3& v0, double* t_apo, Vec3* r_apo, Vec3* v_apo) const;

 private:
  std::vector<Phase> phases_burn1(const Nav& n) const;
  std::vector<Phase> phases_final(const Nav& n) const;
  PegTarget target_burn1() const;
  void do_call(const Nav& n, int max_iter, bool pre);
  void choose_plane(const Vec3& r, const Vec3& v);

  GuidanceConfig c_;
  fts::d3::VehicleSpec v_;
  const Environment* env_;
  Peg peg_;
  GuidePhase phase_ = GuidePhase::Waiting;
  bool two_burn_ = false;
  double r_d1_ = 0, v_d1_ = 0, a_star_ = 0, f_target1_ = 0;
  int final_stage_ = 0;   // last stage that can burn (lowered only after a guidance cut)
  int peg_final_ = 0;     // final stage of the last first-burn call
  int armed_ = 0;         // burn (1, 2) whose cutoff condition is armed
  int armed_stage_ = -1;  // stage burning at the last armed check
  double t_pred_ = 1e300; // predicted cutoff time of the last call
  double t_ign_start_ = -1;  // ignition of the PEG start stage
  void freeze_check(const Nav& n);
  Vec3 i_y_;
  bool plane_set_ = false;
  double next_call_ = 1e300;
  // sensed velocity between calls
  double t_prev_ = 0;
  Vec3 v_prev_, g_prev_;
  bool have_prev_ = false;
  // second burn
  Vec3 r_ig_, v_ig_, dir2_;
  double t_ig_ = -1;
  GuidanceStats st_;
  std::array<double, kMaxStages> mdot_{}, thrust_{};
};

}  // namespace fts::d4
