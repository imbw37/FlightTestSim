#pragma once
// One 6DOF ascent (SPEC sections 1-7): translation in ECI, rotation with the variable-mass
// equation, distributed aerodynamics, gimbal + thrusters, commanded attitude, events
// (staging, fairing, restart test) and the optional disturbances.
//
// Time stepping: control frames of control_dt (1 ms); inside a frame the command, gimbal
// command and thruster torques are held and the state is integrated with fixed-step RK4 of
// dt (= control_dt, or a divisor of it for N1). A frame that would pass a known event time
// (burnout, end of a coast or of the restart burn) is shortened to end exactly there.
// Condition-based events (fairing separation, command phase changes) are handled at frame
// boundaries.
#include <array>
#include <atomic>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "aero_dist.hpp"
#include "command.hpp"
#include "controller.hpp"
#include "eom.hpp"
#include "gust.hpp"
#include "margins.hpp"
#include "mass_model.hpp"
#include "rules.hpp"
#include "world.hpp"

namespace fts::d3 {

// Bumped whenever the flight physics or control code changes (part of the result-cache key).
inline constexpr int kFlightCodeVersion = 2;

struct Disturbances {
  double misalign_angle = 0;       // thrust misalignment [rad] (fixed w.r.t. the body)
  double misalign_azimuth = rules::kW1MisalignAzDeg * 3.14159265358979323846 / 180.0;  // from +pitch
  Vec3 sep_rate;                   // body rate added after each stage separation [rad/s]
  GustSpec gust;                   // SPEC 7.3 (none by default)
  double liftoff_roll_rate = 0;    // roll-thruster sizing case only [rad/s]
};

struct ThrusterLimits {
  std::array<double, kMaxStages> roll{}, pitch_yaw{};  // [N m] per stage (bottom stage of the configuration)
};

struct FlightConfig {
  VehicleSpec vehicle;
  fts::d2::AeroOptions aero_options;  // plant
  AeroVariation aero_var;             // plant
  bool jet_damping = true;            // plant: -mdot r_e x (w x r_e) and the exit-area term
  bool inertia_rate = true;           // plant: -Idot w (variant runs only)
  bool cmd_sees_gust = false;         // guidance follows the gusty air velocity (reported variant)
  // [가정] the gimbal integrator is reset to 0 at every engine shutdown (stage coast, restart
  // coast); true keeps it across the coast (reported variant)
  bool keep_integrator = false;
  // D4 variant "재점화 적분 유지": keep (frozen) the gimbal integrator only across a coast after which
  // the SAME engine restarts (guided coast, restart-test coast); a stage separation still resets
  bool keep_integrator_restart = false;
  CommandParams cmd;
  ControlDesign ctl;
  GimbalLimits gimbal;
  ThrusterLimits rcs;
  Disturbances dist;
  bool restart_test = true;
  double restart_fraction = 0.7, restart_coast = 60.0, restart_burn = 10.0;
  double stage_coast = rules::kStageCoastS;
  double dt = 1e-3, control_dt = 1e-3, schedule_dt = 0.1;
  double log_dt = 0.1;  // time-history rows; <= 0: none
  double t_max = 3000;
  double window = rules::kWindowS;  // seconds after separation / re-ignition with the larger limit
  // D4 guided flights: Earth-relative launch azimuth [rad] from the guidance plan. NaN (the
  // default, D3) = launch_azimuth() of the vehicle's target.
  double azimuth_relative = std::numeric_limits<double>::quiet_NaN();
  // Checked by run() every 1,000 frames (also before the first); when set, run() stops early
  // and cancelled() is true.
  const std::atomic<bool>* cancel = nullptr;
};

struct FlightEvent {
  double t;
  std::string what;
};

struct LogRow {
  double t, alt, speed_air, q_inf, mach, alpha, err, err_p, err_y, err_r, gp, gy, gp_cmd, gy_cmd;
  double mass, s_cg, it, thrust, c_aero, c_jet, idot_t, coriolis_ratio, rcs_x, rcs_y, rcs_z;
  double wn, kp, kd, m_alpha, m_delta, gust, phase, wx, wy, wz, heating, lambda_aero;
  Vec3 r_eci, v_eci;   // playback: ECI position of the CG [m], velocity [m/s]
  Quat q_body_to_eci;  // playback: attitude
};

struct FlightMetrics {
  double max_err_outside = 0, t_max_err_outside = 0;  // outside the 3 s windows [rad]
  double max_err_window = 0, t_max_err_window = 0;
  double q_max = 0, t_q_max = 0, alt_q_max = 0;
  double max_alpha_maxq = 0;     // alpha where q >= 0.8 q_max [rad]
  double max_alpha_atmos = 0;    // alpha where q >= 1 kPa
  double max_sat_episode = 0, t_max_sat_episode = 0;  // gimbal saturation (angle or rate), any axis [s]
  double total_sat_time = 0;
  // gimbal use while an engine burns (actual angle and rate), per axis [rad], [rad/s]
  double max_gimbal = 0, max_gimbal_rate = 0;
  double max_gimbal_p = 0, max_gimbal_y = 0, max_rate_p = 0, max_rate_y = 0;
  double t_max_gimbal = 0, t_max_gimbal_rate = 0;
  int where_gimbal = 0, where_rate = 0;  // windows holding the maximum: bits 1 kick, 2 gust, 4 after ignition
  // maxima per window (kick, gust, after ignition, other = outside all three) [rad], [rad/s]
  double seg_gimbal[4] = {0, 0, 0, 0}, seg_rate[4] = {0, 0, 0, 0};
  double max_rcs_sat_episode = 0;
  double max_coriolis_ratio = 0, max_added_mass_ratio = 0, max_added_inertia_ratio = 0;
  double max_heating_at_fairing = 0, q_at_fairing = 0;
  double apogee_alt = 0, perigee_alt = 0, final_alt = 0, final_speed = 0;
  // segment maxima of the attitude error [rad] (diagnosis; windows included where noted)
  double err_stage1 = 0;      // first-stage burn (lift-off .. stage-1 separation), SPEC 9.4 item 3
  double err_ignition = 0;    // 0..5 s after each ignition / re-ignition (includes windows)
  double err_upper = 0;       // after the first separation, outside the windows
  double t_sep1 = 0;
  Vec3 r_sep1, v_sep1;        // ECI state at stage-1 separation (path deviation, SPEC 9.8)
  // gust (SPEC 7.4): entry / exit time, window = entry - 1 s .. exit + 7 s
  double t_gust_in = -1, t_gust_out = -1;
  double gw_gimbal = 0, gw_gimbal_rate = 0, gw_err = 0, gw_alpha = 0, t_gw_gimbal = 0, t_gw_rate = 0;
  double t_kick = -1, t_air = -1;  // command: pitch-over start, start of velocity following
  // stability margins (SPEC 9.3) at every gain update while an engine burns: plant side of the
  // case, gains of the design. Minima and their times; unstable = frozen closed loop unstable.
  double pm_min = 1e300, t_pm_min = 0, gr_min = 1e300, t_gr_min = 0, gi_min = 1e300, t_gi_min = 0;
  int margin_updates = 0, unstable_updates = 0;
  double t_first_unstable = -1;
  double t_end = 0, cpu_s = 0;
  long frames = 0;
  // judge prerequisites (SPEC 9.2): finite state to the end, all planned events done
  // (separations, ignitions, fairing, restart test), design pole p3 > 0 at every gain update
  // with an engine burning
  bool finite = true, events_ok = false, p3_ok = true;
  double p3_min = 1e300;
  bool pass_attitude() const;
  bool pass_alpha() const;
  bool pass_saturation() const;
  bool pass_prerequisites() const { return finite && events_ok && p3_ok; }
  bool pass() const { return pass_prerequisites() && pass_attitude() && pass_alpha() && pass_saturation(); }
  // margins against the criteria of SPEC 9.2 (reference: 6 dB / 30 deg, sensitivity: 3 dB / 20 deg)
  bool pass_margins(bool reference_case) const;
};

struct FrameRecord {  // per control frame, for windows and post-processing
  double t;  // double: event times are compared with it (float lost the first frame after an ignition)
  float q, alpha, err;
  float gimbal, rate;  // max |actual angle|, |actual rate| of the two axes while an engine burns, else 0
};

class Flight;

// Optional guidance connection for the D4 experiment (null = the D3 flight unchanged). With a
// guidance the restart test is not used; the guidance gives the raw command at every frame,
// cuts the engine by a state condition located inside the frame, and chooses the re-ignition.
class FlightGuidance {
 public:
  virtual ~FlightGuidance() = default;
  // Raw commanded attitude at the frame start (the D3 command smoothing still applies).
  virtual Quat raw_command(const Flight& f) = 0;
  // Frame length during a guided coast (engine off, not a stage coast); <= control_dt: normal.
  // A longer frame is integrated with one RK4 step of that length.
  virtual double coast_frame_length(const Flight& f) = 0;
  // After every frame with the engine burning: y0 / y1 are the states at the frame start / end
  // (y1 already integrated). Returns true with *y_cut (inside the frame, from integrate()) when
  // the guidance cuts the engine.
  virtual bool cutoff(const Flight& f, const State& y0, const State& y1, double len, State* y_cut) = 0;
  // Called after a guidance cutoff (and the separation of the cut stage if it was not the last):
  // the re-ignition time, or < 0 when the flight ends.
  virtual double after_cutoff(const Flight& f) = 0;
};

class Flight {
 public:
  Flight(const FlightConfig& cfg, const World& world);

  bool done() const { return done_; }
  bool cancelled() const { return cancelled_; }  // run() stopped by FlightConfig::cancel
  void step_frame();
  void run();
  void finish();  // computes the metrics that need the whole flight

  const FlightConfig& config() const { return cfg_; }
  FlightConfig& mutable_config() { return cfg_; }
  const State& state() const { return y_; }
  State& mutable_state() { return y_; }
  const Configuration& configuration() const { return conf_; }
  const FlightMetrics& metrics() const { return m_; }
  const std::vector<FlightEvent>& events() const { return events_; }
  const std::vector<LogRow>& log() const { return log_; }
  const std::vector<FrameRecord>& frames() const { return rec_; }
  const CommandGenerator& command() const { return cmdgen_; }
  const PitchGains& gains() const { return gains_; }
  const PlantCoefficients& plant_coefficients() const { return plant_; }
  bool engine_on() const { return engine_on_; }
  double attitude_error_now() const;
  Vec3 attitude_error_vector() const;
  void force_schedule_update() { next_schedule_ = -1; }
  // D4: connect a guidance (before the first step_frame; not owned).
  void set_guidance(FlightGuidance* g) { guide_ = g; }
  CommandGenerator& mutable_command() { return cmdgen_; }
  bool in_stage_coast() const { return seg_ == Seg::Coast; }
  bool in_guided_coast() const { return seg_ == Seg::GuidedCoast; }
  double segment_end() const { return seg_end_; }
  // RK4 integration of the frame from y0 over len with the current frame inputs (gimbal
  // command, thruster torque), the same arithmetic as step_frame without side effects.
  State integrate(const State& y0, double len) const;
  // C1: hold the applied command (zero command rate) from now on.
  void freeze_command(bool on) { freeze_cmd_ = on; }
  // Last stability margins computed (step M) and the case-side plant they used.
  const LoopMargins& margins() const { return margins_; }
  const PlantCoefficients& case_plant() const { return plant_case_; }

  // Plant derivative with the current frame inputs (used by C1 for the linearisation).
  struct Diag {
    AtmosphereState atm{};
    double alt = 0, q_inf = 0, mach = 0, alpha = 0, thrust = 0, heating = 0;
    Vec3 v_air_eci, v_air_body, wind_eci;
    MassProperties mp;
    AeroLoads aero;
    Vec3 m_thrust, m_rcs;
    RotationMoments rot;
    double coriolis_ratio = 0, added_mass_ratio = 0, added_inertia_ratio = 0;
  };
  StateDot derivative(const State& s, Diag* d = nullptr) const;
  // Gimbal command and thruster torque used in the current frame (C1 linearisation)
  void set_frame_inputs(double gp_cmd, double gy_cmd, const Vec3& rcs) {
    gp_cmd_ = gp_cmd;
    gy_cmd_ = gy_cmd;
    rcs_torque_ = rcs;
  }
  // Nominal (controller) aero model of the current configuration, nullptr after the fairing.
  const DistributedAero* controller_aero() const { return aero_ctl_; }
  const DistributedAero* plant_aero() const { return aero_plant_; }
  double thrust_now(double pressure) const;
  double mdot_now() const;
  // Pitch-plane coefficients at state s. reference = true: the controller's view (reference
  // aero model, jet damping and Idot on); false: the case's real vehicle (plant aero model and
  // variation, jet damping / Idot as configured).
  PlantCoefficients compute_plant_coefficients(const State& s, const AtmosphereState& atm,
                                               bool reference = true) const;

 private:
  void update_aero_models();
  void schedule(const AtmosphereState& atm);
  void control(const Diag& d, double frame_len);
  void separate_stage();
  void separate_fairing();
  void shift_cg(const MassProperties& before, double front_before);
  // Gust wind (ECI) and its derivative at state s (SPEC 7.3).
  void wind(const State& s, Vec3* w, Vec3* wdot) const;
  void record(const Diag& d);
  void event(const std::string& what);

  FlightConfig cfg_;
  const World* world_;
  MassModel mass_;
  Configuration conf_;
  State y_;
  CommandGenerator cmdgen_;
  LaunchAzimuth az_;
  const DistributedAero* aero_plant_ = nullptr;
  const DistributedAero* aero_ctl_ = nullptr;

  // segment state
  enum class Seg { Burn, Coast, RestartCoast, RestartBurn, Done, GuidedCoast };
  Seg seg_ = Seg::Burn;
  bool engine_on_ = true, done_ = false;
  double seg_end_ = 0;          // coast / restart-burn end time
  double prop_end_ = 0;         // propellant level that ends the current burn
  double gp_cmd_ = 0, gy_cmd_ = 0;
  double ui_p_ = 0, ui_y_ = 0;  // integral contributions [rad]
  bool gp_angle_sat_ = false;
  Vec3 rcs_torque_;
  PitchGains gains_;
  PlantCoefficients plant_, plant_case_;
  LoopMargins margins_;
  double next_schedule_ = -1, next_log_ = 0;
  double last_q_ = 0;
  std::vector<std::pair<double, double>> windows_;
  double sat_ep_start_ = -1, sat_last_ = -1e9, rcs_sat_run_ = 0;
  FlightMetrics m_;
  std::vector<FlightEvent> events_;
  std::vector<LogRow> log_;
  std::vector<FrameRecord> rec_;
  Diag last_;
  bool stage1_separated_ = false;
  double last_cmd_t_ = 0;
  bool freeze_cmd_ = false;
  FlightGuidance* guide_ = nullptr;
  int cut_stage_ = -1;
  void guided_cutoff();
  bool cancelled_ = false;
};

}  // namespace fts::d3
