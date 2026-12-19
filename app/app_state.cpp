#include "app_state.hpp"

#include <algorithm>
#include <cmath>
#include <ctime>
#include <fstream>
#include <utility>

#include "fts/sim/app_logic.hpp"
#include "fts/sim/result_csv.hpp"
#include "raylib.h"
#include "rlgl.h"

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
  app.graph_queue.clear();
  app.graph_pngs.clear();
  app.saved_dir.clear();
  app.runner.start(app.inputs, *app.data_dir);
  app.screen = Screen::Progress;
}

void update(AppState& app) {
  if (app.graph_queue.empty() && app.save_countdown > 0 && --app.save_countdown == 0) save_result(app);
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
  app.graph_queue = sim::graph_images(app.result);
  app.graph_pngs.clear();
  app.graph_note.clear();
  app.graph_was_open = app.playback.graphs.open;
  app.graph_was_shown = app.playback.graphs.shown;
}

void capture_graph(AppState& app) {
  if (app.graph_queue.empty() || app.screen != Screen::Playback) return;
  GraphState& g = app.playback.graphs;
  if (!g.capture) return;  // the queue was filled during this frame: the next one draws it
  const sim::GraphImage img = app.graph_queue.front();
  app.graph_queue.erase(app.graph_queue.begin());
  if (!g.drawn || !(g.w >= 1 && g.h >= 1)) {
    app.graph_note = "그래프 창이 너무 작아 그래프 이미지를 저장하지 않았습니다.";
  } else {
    rlDrawRenderBatchActive();
    Image screen = LoadImageFromScreen();  // render pixels: the screen size times the display scale
    const float sx = static_cast<float>(screen.width) / static_cast<float>(GetScreenWidth());
    const float sy = static_cast<float>(screen.height) / static_cast<float>(GetScreenHeight());
    // whole pixels inside the image: ImageCrop copies (int)(y + h) - (int)y rows into a buffer
    // of (int)(w * h) pixels, so a fractional rectangle would overrun it
    const int x0 = std::clamp(static_cast<int>(std::lround(g.x * sx)), 0, screen.width - 1);
    const int y0 = std::clamp(static_cast<int>(std::lround(g.y * sy)), 0, screen.height - 1);
    const int x1 = std::clamp(static_cast<int>(std::lround((g.x + g.w) * sx)), x0 + 1, screen.width);
    const int y1 = std::clamp(static_cast<int>(std::lround((g.y + g.h) * sy)), y0 + 1, screen.height);
    ImageCrop(&screen, {static_cast<float>(x0), static_cast<float>(y0), static_cast<float>(x1 - x0),
                        static_cast<float>(y1 - y0)});
    int size = 0;
    unsigned char* png = ExportImageToMemory(screen, ".png", &size);
    UnloadImage(screen);
    if (png && size > 0) app.graph_pngs.push_back({img.file, std::vector<unsigned char>(png, png + size)});
    else app.graph_note = "그래프 이미지를 만들지 못했습니다.";
    MemFree(png);
  }
  if (app.graph_queue.empty()) {
    g.capture = false;
    g.open = app.graph_was_open;
    g.shown = app.graph_was_shown;
  }
}

void drop_graph_capture(AppState& app) {
  if (app.graph_queue.empty()) return;
  app.graph_queue.clear();
  app.graph_note = "창이 보이지 않아 그래프 이미지를 저장하지 않았습니다.";
  GraphState& g = app.playback.graphs;
  g.capture = false;
  g.open = app.graph_was_open;
  g.shown = app.graph_was_shown;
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
  std::string err = sim::write_result_csv(app.result, app.inputs, dir);
  for (const auto& [name, png] : app.graph_pngs) {
    if (!err.empty()) break;
    std::ofstream out(dir / name, std::ios::binary);
    out.write(reinterpret_cast<const char*>(png.data()), static_cast<std::streamsize>(png.size()));
    out.close();
    if (!out) err = "그래프 이미지를 쓰지 못했습니다: " + sim::path_utf8(dir / name);
  }
  app.graph_pngs.clear();
  app.save_message = err.empty() ? "저장했습니다: " + sim::path_utf8(dir) : err;
  if (err.empty() && !app.graph_note.empty()) app.save_message += " (" + app.graph_note + ")";
  app.saved_dir = err.empty() ? dir : std::filesystem::path();
}

void back_to_setup(AppState& app) {
  app.ask_partial = false;
  app.show_result = false;
  app.save_message.clear();
  app.save_countdown = 0;
  app.graph_queue.clear();
  app.graph_pngs.clear();
  app.saved_dir.clear();
  app.result = {};
  app.playback = {};
  app.screen = Screen::Setup;
}

}  // namespace fts::app
