#pragma once
// State of the demo app: the current screen, the inputs, the data folder and the one worker
// thread that runs the mission. The screen thread never calls physics; it reads the atomics
// of MissionProgress and takes the result after the worker has finished.
#include <atomic>
#include <chrono>
#include <filesystem>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "fts/sim/mission.hpp"
#include "fts/sim/playback.hpp"
#include "fts/sim/result_csv.hpp"  // GraphImage
#include "scene.hpp"

namespace fts::app {

enum class Screen { Setup, Progress, Playback };

// The graph section under the 3D view (ui_panels.cpp). The shown set follows the playback
// phase whenever it changes; the user may pick the other set in between.
struct GraphState {
  bool open = true;
  sim::Phase shown = sim::Phase::Ascent;     // altitude/speed/dynamic pressure, or the daily means
  sim::Phase followed = sim::Phase::Ascent;  // the playback phase `shown` last followed
  // 결과 저장's graph images (capture_graph): this frame draws `shown` for a capture, without the
  // current-time line; `drawn` is set when the plots were drawn (not when the window was too small)
  bool capture = false, drawn = false;
  float x = 0, y = 0, w = 0, h = 0;  // the graph window this frame [screen px]
};

// The playback screen (ui_playback.cpp), set up from AppState::result on its first frame.
struct PlaybackState {
  bool ready = false;
  sim::PlaybackClock clock;
  std::vector<sim::TimeMark> marks;  // on the time bar
  SceneData scene;
  SceneView view;
  GraphState graphs;
  // The event list's highlighted row (ui_panels.cpp) when it was last scrolled into view:
  // -1 none passed yet, -2 not drawn yet (the first frame scrolls too).
  int event_in_view = -2;
  int event_clicked = -1;  // the event row last clicked (of events at the same time, it stays highlighted)
};

// One mission computation on one std::jthread (physics, NRLMSISE-00 included, runs only there).
class MissionRunner {
 public:
  MissionRunner() = default;
  ~MissionRunner();  // cancels a running computation and waits for it
  MissionRunner(const MissionRunner&) = delete;
  MissionRunner& operator=(const MissionRunner&) = delete;

  // Starts run_mission on the worker. Only when !active().
  void start(const sim::MissionInputs& in, const std::filesystem::path& data_dir);
  bool active() const { return worker_.joinable(); }  // started and the result not yet taken
  bool finished() const { return done_.load(std::memory_order_acquire); }
  void cancel() { cancel_.store(true); }
  bool cancel_requested() const { return cancel_.load(); }
  // After finished(): joins the worker and hands over the result.
  sim::MissionResult take_result();

  const sim::MissionProgress& progress() const { return progress_; }
  double elapsed_s() const;  // wall-clock seconds since start()

 private:
  sim::MissionProgress progress_;
  std::atomic<bool> cancel_{false};
  std::atomic<bool> done_{false};
  sim::MissionResult result_;  // written by the worker, read after done_ (acquire)
  std::chrono::steady_clock::time_point started_{};
  std::jthread worker_;  // declared last: joined before the members it uses are destroyed
};

struct AppState {
  Screen screen = Screen::Setup;
  sim::MissionInputs inputs;
  std::optional<std::filesystem::path> data_dir;      // nullopt: start is blocked
  std::vector<std::filesystem::path> data_searched;   // the folders searched (for the message)
  std::string font_name;                              // the screen font in use (info window)
  bool show_info = false;
  std::filesystem::path exe_dir;                      // the results folder is made next to it

  MissionRunner runner;
  double ascent_wall_s = -1;    // wall-clock seconds of the ascent, once the orbit stage is seen
  double run_wall_s = 0;        // wall-clock seconds of the whole run, once the result is taken
  bool ask_partial = false;     // orbit run cancelled: ask 지금까지 결과로 재생 / 설정으로
  sim::MissionResult result;    // the finished (or cancelled-in-orbit) mission
  std::string run_error;        // error of the last run, shown on the setup screen
  PlaybackState playback;       // reset with the result
  bool show_result = false;     // the result summary window (ui_panels.cpp)
  std::string save_message;     // 결과 저장: "저장하는 중입니다…", then the folder or the error
  // the graph images of a pending 결과 저장: still to capture (one per frame), captured (file
  // name, PNG bytes), why one was left out; the graph section's state to restore afterwards
  std::vector<sim::GraphImage> graph_queue;
  std::vector<std::pair<std::string, std::vector<unsigned char>>> graph_pngs;
  std::string graph_note;
  bool graph_was_open = true;
  sim::Phase graph_was_shown = sim::Phase::Ascent;
  int save_countdown = 0;       // > 0: a 결과 저장 is pending; update() writes when it reaches 0
  char settings_name[256] = {};  // the setup screen's settings file name (UTF-8)
  int settings_pick = -1;        // the chosen file of the settings folder's list
  std::string settings_message;  // the last save or load: the file, or why it failed
  std::filesystem::path saved_dir;  // folder of the last successful 결과 저장 (empty: none)
};

// Starts the mission with the current inputs on the worker and shows the progress screen.
void start_mission(AppState& app);
// Once per frame: runs a pending 결과 저장 (request_save), records the ascent's wall time and,
// when the worker has finished, takes the result: an error or a cancel during the ascent returns to the setup screen, a cancel during
// the orbit run asks what to do, a finished mission goes to playback.
void update(AppState& app);
// The answer to the question after a cancel during the orbit run.
void play_partial(AppState& app);
void back_to_setup(AppState& app);
// 결과 저장 (the button): shows "저장하는 중입니다…", queues the graph images (sim::graph_images:
// the next frames draw each set once and capture_graph takes it), then lets update() write the
// files two frames after the last capture, so the message is on screen while a large result is
// written (20 years of orbit: about 140 MB, several seconds).
void request_save(AppState& app);
// After a frame is drawn, before EndDrawing (main.cpp): takes the graph image this frame drew
// (the graph window's rectangle of the frame, as PNG) and moves on to the next one; restores
// the graph section when the last is taken. A window too small for the plots gives no image
// (graph_note says so). drop_graph_capture: none at all (the window is minimised).
void capture_graph(AppState& app);
void drop_graph_capture(AppState& app);
// Writes the CSV files and the captured graph images of the result into
// <exe_dir>/results/result_<local time>/ now; save_message tells where (or why not), saved_dir
// is set on success.
void save_result(AppState& app);

// Screens (ui_setup.cpp, ui_progress.cpp, ui_playback.cpp). `top` is the banner height [px].
void draw_setup(AppState& app, float top);
void draw_progress(AppState& app, float top);
void draw_playback(AppState& app, float top);
// Auto-demo: the playback paused at world time t with camera `camera` in its default view.
void playback_show(AppState& app, double t, SceneCamera camera);

}  // namespace fts::app
