#include "app_state.hpp"

#include <ctime>
#include <utility>

#include "fts/sim/app_logic.hpp"
#include "fts/sim/result_csv.hpp"

namespace fts::app {

MissionRunner::~MissionRunner() {
  cancel_.store(true);  // run_mission checks the flag every second of flight / orbit step
  if (worker_.joinable()) worker_.join();
}

void MissionRunner::start(const sim::MissionInputs& in, const std::filesystem::path& data_dir) {
  // No stale values from a previous run on the first progress frames.
  progress_.stage = sim::kStageWaiting;
  progress_.plan_flights = 0;
  progress_.fraction = 0.0;
  progress_.sim_time = 0.0;
  progress_.mean_alt_km = 0.0;
  progress_.f107 = 0.0;
  progress_.ascent_end_time = 0.0;
  cancel_.store(false);
  done_.store(false);
  started_ = std::chrono::steady_clock::now();
  worker_ = std::jthread([this, in, data_dir] {
    result_ = sim::run_mission(in, data_dir, progress_, cancel_);  // never throws
    done_.store(true, std::memory_order_release);
  });
}

sim::MissionResult MissionRunner::take_result() {
  worker_.join();
  return std::exchange(result_, sim::MissionResult{});
}

double MissionRunner::elapsed_s() const {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - started_).count();
}

void start_mission(AppState& app) {
  if (!app.data_dir || app.runner.active()) return;
  app.run_error.clear();
  app.ascent_wall_s = -1;
  app.run_wall_s = 0;
  app.ask_partial = false;
  app.result = {};
  app.playback = {};
  app.show_result = false;
  app.save_message.clear();
  app.save_countdown = 0;
  app.saved_dir.clear();
  app.runner.start(app.inputs, *app.data_dir);
  app.screen = Screen::Progress;
}

void update(AppState& app) {
  if (app.save_countdown > 0 && --app.save_countdown == 0) save_result(app);
  if (!app.runner.active()) return;
  // ascent_end_time is set when the orbit stage starts (never after a cancel during the ascent)
  if (app.ascent_wall_s < 0 && app.runner.progress().ascent_end_time.load() > 0)
    app.ascent_wall_s = app.runner.elapsed_s();
  if (!app.runner.finished()) return;
  app.run_wall_s = app.runner.elapsed_s();
  sim::MissionResult r = app.runner.take_result();
  if (!r.error_ko.empty()) {
    app.run_error = r.error_ko;
    app.screen = Screen::Setup;
  } else if (r.cancelled && !r.orbit.cancelled) {  // cancelled during the ascent
    app.screen = Screen::Setup;
  } else {
    app.result = std::move(r);
    if (app.result.orbit.cancelled) app.ask_partial = true;  // the progress screen asks
    else app.screen = Screen::Playback;
  }
}

void play_partial(AppState& app) {
  app.ask_partial = false;
  app.screen = Screen::Playback;
}

void request_save(AppState& app) {
  app.save_message = "저장하는 중입니다…";
  app.save_countdown = 2;  // this frame and the next show the message, then update() writes
}

void save_result(AppState& app) {
  const std::time_t now = std::time(nullptr);
  std::tm tm{};
#ifdef _WIN32
  localtime_s(&tm, &now);
#else
  localtime_r(&now, &tm);
#endif
  const std::filesystem::path dir = app.exe_dir / "results" /
                                    sim::result_folder_name(tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour,
                                                            tm.tm_min, tm.tm_sec);
  const std::string err = sim::write_result_csv(app.result, app.inputs, dir);
  app.save_message = err.empty() ? "저장했습니다: " + sim::path_utf8(dir) : err;
  app.saved_dir = err.empty() ? dir : std::filesystem::path();
}

void back_to_setup(AppState& app) {
  app.ask_partial = false;
  app.show_result = false;
  app.save_message.clear();
  app.save_countdown = 0;
  app.saved_dir.clear();
  app.result = {};
  app.playback = {};
  app.screen = Screen::Setup;
}

}  // namespace fts::app
