#pragma once
// 6DOF guided flight (SPEC 7): the D3 flight (decision 0006 model and values, library
// fts_d3_control) with the D4 guidance connected through Flight's FlightGuidance hook.
//   - before the PEG start: the attitude-program table of the planner (SPEC 4.1), 10 Hz, linear
//     interpolation, normalised; roll as decision 0006 (CommandGenerator::from_direction)
//   - after: the shared Guidance (PEG, coast attitude, second burn)
//   - engine cutoff: the guidance's state condition, root found inside the 1 ms frame by
//     re-integrating the frame (Illinois), |f - target| <= cutoff_tol
//   - guided coast after the first cutoff: frames of h_coast (one RK4 step each), 1 ms again from
//     5 s before the re-ignition (SPEC 7.3, S11)
#include <vector>

#include "flight.hpp"
#include "guidance.hpp"
#include "planner.hpp"

namespace fts::d4 {

using fts::d3::Flight;
using fts::d3::State;

struct GuidedStats {
  double max_table_cmd_diff = 0;  // applied command vs table before the PEG start [rad] (V6)
  double ang_prog_peg = -1;       // last program direction vs first PEG direction [rad]
  double f_resid1 = -1, f_resid2 = -1;  // |f - target| at the cutoffs [m]
  double cut_len1 = -1, cut_len2 = -1;  // length of the shortened cutoff frame [s]
  double max_cmd_rate_peg = 0;    // applied-command rate after the PEG start, burn 1 [rad/s]
  double burned = 0, dropped = 0, m0 = 0;  // V8 bookkeeping [kg]
  bool depleted = false;          // the last stage ran out of propellant
  double t_peg_start = -1;
  Vec3 r_cut1, v_cut1, r_cut2, v_cut2;  // states at the guidance cutoffs (V5)
  // state at the re-ignition (stage S: h_coast) and the largest attitude error in the guided coast
  double t_reign = -1;
  Vec3 r_reign, v_reign;
  fts::d3::Quat q_reign;
  double max_err_coast = 0;  // [rad]
  int cut_stage1 = -1;                  // stage burning at the first cutoff
  double cut_prop1 = 0;                 // its propellant at the cut [kg]
  long frames_coast = 0;
};

class GuidedFlight : public fts::d3::FlightGuidance {
 public:
  GuidedFlight(const GuidanceConfig& gc, const fts::d3::VehicleSpec& v, const Environment& env,
               const std::vector<TableSample>& table, double h_coast);

  fts::d3::Quat raw_command(const Flight& f) override;
  double coast_frame_length(const Flight& f) override;
  bool cutoff(const Flight& f, const State& y0, const State& y1, double len, State* y_cut) override;
  double after_cutoff(const Flight& f) override;
  // After Flight::run(): closes the bookkeeping of the last frame.
  void finish(const Flight& f);

  const Guidance& guidance() const { return g_; }
  const GuidedStats& stats() const { return st_; }
  double mass(const fts::d3::Configuration& c, const fts::d3::PropArray& prop) const;
  Vec3 table_direction(double t) const;

 private:
  Nav nav(const Flight& f, const State& y, bool need_q) const;
  void bookkeeping(const Flight& f);

  Guidance g_;
  fts::d3::VehicleSpec v_;
  const Environment* env_;
  std::vector<TableSample> table_;
  double h_coast_;
  GuidedStats st_;
  // bookkeeping between frames
  bool have_last_ = false;
  double t_last_ = 0;
  bool engine_last_ = false;
  int stage_last_ = 0;
  bool fairing_last_ = true;
  int burn_stage_last_ = 0;
  Vec3 table_last_;
  bool table_last_valid_ = false;
  double cut_prop_ = 0;
  bool cut_sep_pending_ = false;
  bool was_gcoast_ = false;
};

}  // namespace fts::d4
