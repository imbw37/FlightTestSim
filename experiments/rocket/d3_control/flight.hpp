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
//
// External upper-stage guidance (FlightConfig::upper_guidance, demo prototype): once the
// last stage has been ignited, the hook is called at the start of every control frame and
// decides engine on/off, an optional thrust direction and the end of the flight; the
// built-in restart test is then not used. Without the hook the flight is unchanged.
#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "aero_dist.hpp"
#include "command.hpp"
#include "controller.hpp"
#include "eom.hpp"
#include "mass_model.hpp"
#include "world.hpp"

namespace fts::d3 {

struct Disturbances {
  double misalign_angle = 0;       // thrust misalignment [rad] (fixed w.r.t. the body)
  double misalign_azimuth = 0.785398163397448;  // [rad] about the axis from +pitch (45 deg)
  Vec3 sep_rate;                   // body rate added after each stage separation [rad/s]
  double gust_speed = 0;           // 1 - cos gust, peak [m/s]
  double gust_duration = 3.0;      // [s]
  double gust_start = -1;          // [s]; < 0 = none
  double gust_azimuth = 1.5707963267948966;  // from the launch azimuth (90 deg = crosswind)
  double liftoff_roll_rate = 0;    // roll-thruster sizing case only [rad/s]
};

struct ThrusterLimits {
  std::array<double, kMaxStages> roll{}, pitch_yaw{};  // [N m] per stage (bottom stage of the configuration)
};

// Inputs of the external upper-stage guidance (true state at the start of a control frame).
struct UpperStageInputs {
  double t = 0;            // [s] since lift-off
  Vec3 r, v;               // ECI position of the CG [m], velocity [m/s]
  double mass = 0;         // vehicle mass [kg]
  double prop_left = 0;    // propellant of the last stage [kg]
  int stage = 0;           // stage index, 0 = stage 1 (always the last stage, n_stages() - 1)
  bool engine_on = false;  // engine state before this decision
};
struct UpperStageDecision {
  bool engine_on = true;  // ignored (engine stays off) when no propellant is left
  bool steer = false;     // true: commanded body x axis along thrust_dir_eci (2 deg/s limit)
  Vec3 thrust_dir_eci;    // need not be unit length
  bool finished = false;  // end the flight now ("payload separation")
};
using UpperStageGuidance = std::function<UpperStageDecision(const UpperStageInputs&)>;

struct FlightConfig {
  VehicleSpec vehicle;
  fts::d2::AeroOptions aero_options;  // plant
  AeroVariation aero_var;             // plant
  bool jet_damping = true;            // plant: -mdot r_e x (w x r_e) and the exit-area term
  bool inertia_rate = true;           // plant: -Idot w (variant runs only)
  CommandParams cmd;
  ControlDesign ctl;
  GimbalLimits gimbal;
  ThrusterLimits rcs;
  Disturbances dist;
  bool restart_test = true;
  double restart_fraction = 0.7, restart_coast = 60.0, restart_burn = 10.0;
  double stage_coast = 2.0;
  double dt = 1e-3, control_dt = 1e-3, schedule_dt = 0.1;
  double log_dt = 0.1;  // time-history rows; <= 0: none
  double t_max = 3000;
  double window = 3.0;  // seconds after separation / re-ignition with the 3 deg limit
  // Empty: built-in schedule (restart test above). Set: called every control frame after the
  // last stage's ignition; restart_test is ignored. The flight ends ("payload separation")
  // when it returns finished, or 1 s after the engine stopped with the last stage empty.
  UpperStageGuidance upper_guidance;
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
  double q_max = 0, t_q_max = 0;
  double max_alpha_maxq = 0;     // alpha where q >= 0.8 q_max [rad]
  double max_alpha_atmos = 0;    // alpha where q >= 1 kPa
  double max_sat_episode = 0, t_max_sat_episode = 0;  // gimbal saturation (angle or rate), any axis [s]
  double total_sat_time = 0;
  double max_gimbal = 0, max_gimbal_rate = 0;          // used [rad], [rad/s]
  double max_rcs_sat_episode = 0;
  double max_coriolis_ratio = 0, max_added_mass_ratio = 0, max_added_inertia_ratio = 0;
  double max_heating_at_fairing = 0, q_at_fairing = 0;
  double apogee_alt = 0, perigee_alt = 0, final_alt = 0, final_speed = 0;
  // segment maxima of the attitude error [rad] (diagnosis; windows included where noted)
  double err_stage1 = 0;      // first-stage burn
  double err_gust = 0;        // gust start - 1 s .. gust end + 7 s
  double err_ignition = 0;    // 0..5 s after each ignition / re-ignition (includes windows)
  double err_upper = 0;       // after the first separation, outside the windows
  double t_sep1 = 0;
  double t_end = 0, cpu_s = 0;
  long frames = 0;
  bool pass_attitude() const;
  bool pass_alpha() const;
  bool pass_saturation() const;
  bool pass() const { return pass_attitude() && pass_alpha() && pass_saturation(); }
};

struct FrameRecord {  // per control frame, for windows and post-processing
  float t, q, alpha, err;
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
  // C1: hold the applied command (zero command rate) from now on.
  void freeze_command(bool on) { freeze_cmd_ = on; }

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
  PlantCoefficients compute_plant_coefficients(const State& s, const AtmosphereState& atm) const;

 private:
  void update_aero_models();
  void schedule(const AtmosphereState& atm);
  void control(const Diag& d, double frame_len);
  void separate_stage();
  void separate_fairing();
  void shift_cg(const MassProperties& before, double front_before);
  void wind(double t, const Vec3& r, Vec3* w, Vec3* wdot) const;
  void record(const Diag& d);
  void event(const std::string& what);
  bool restart_test_active() const { return cfg_.restart_test && !cfg_.upper_guidance; }
  void guide();  // external upper-stage guidance, start of a frame (Seg::Guided)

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
  enum class Seg { Burn, Coast, RestartCoast, RestartBurn, Guided, Done };
  Seg seg_ = Seg::Burn;
  bool engine_on_ = true, done_ = false;
  double seg_end_ = 0;          // coast / restart-burn end time
  double prop_end_ = 0;         // propellant level that ends the current burn
  double gp_cmd_ = 0, gy_cmd_ = 0;
  double ui_p_ = 0, ui_y_ = 0;  // integral contributions [rad]
  bool gp_angle_sat_ = false;
  Vec3 rcs_torque_;
  PitchGains gains_;
  PlantCoefficients plant_;
  double next_schedule_ = -1, next_log_ = 0;
  double last_q_ = 0;
  std::vector<std::pair<double, double>> windows_;
  double sat_run_[2] = {0, 0}, rcs_sat_run_ = 0;
  FlightMetrics m_;
  std::vector<FlightEvent> events_;
  std::vector<LogRow> log_;
  std::vector<FrameRecord> rec_;
  Diag last_;
  bool stage1_separated_ = false;
  double last_cmd_t_ = 0;
  bool freeze_cmd_ = false;
  bool cancelled_ = false;
  double t_engine_off_ = 0;  // Seg::Guided: last engine stop
};

}  // namespace fts::d3
