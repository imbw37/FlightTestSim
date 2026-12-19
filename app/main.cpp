// FlightTestSim demo prototype: the window, the screen switching (design 8) and the auto-demo
// mode that computes with fixed inputs, captures the screens and exits (design 10).
//
//   FlightTestSim [--auto-demo <out_dir>] [--rocket A|B] [--mode launch|satellite] [--days N]
//
// --rocket, --mode and --days set the initial inputs (payload default of the rocket, the
// satellite-only mode with its default orbit, orbit days).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#include "app_state.hpp"
#include "fts/sim/app_logic.hpp"
#include "fts/sim/playback.hpp"
#include "fts/sim/input_check.hpp"
#include "fts/sim/result_csv.hpp"
#include "gl_check.hpp"
#include "imgui.h"
#include "implot.h"
#include "paths.hpp"
#include "raylib.h"
#include "rlImGui.h"
#include "rlgl.h"
#include "scene.hpp"
#include "ui_common.hpp"

namespace fs = std::filesystem;
namespace sim = fts::sim;
using namespace fts::app;  // (no `using namespace fts`: its namespace `app` would clash with the variables)

namespace {

constexpr int kWidth = 1600, kHeight = 900;  // at 100 % display scale
constexpr float kFontPx = 18.0f;
constexpr const char* kTitle = "FlightTestSim 시연판";

struct Options {
  std::optional<fs::path> demo_out;
  sim::RocketId rocket = sim::RocketId::A;
  sim::MissionMode mode = sim::MissionMode::Launch;
  std::optional<double> days;
};

std::optional<Options> parse_args(int argc, char** argv) {
  Options o;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (i + 1 >= argc) return std::nullopt;  // every option takes a value
    const std::string value = argv[++i];
    if (arg == "--auto-demo") {
      o.demo_out = fs::path(value);
    } else if (arg == "--rocket" && (value == "A" || value == "B")) {
      o.rocket = value == "A" ? sim::RocketId::A : sim::RocketId::B;
    } else if (arg == "--mode" && (value == "launch" || value == "satellite")) {
      o.mode = value == "launch" ? sim::MissionMode::Launch : sim::MissionMode::SatelliteOnly;
    } else if (arg == "--days") {
      char* end = nullptr;
      const double d = std::strtod(value.c_str(), &end);
      if (end == value.c_str() || *end != '\0' || !(d > 0 && d <= 7305)) return std::nullopt;
      o.days = d;
    } else {
      return std::nullopt;
    }
  }
  return o;
}

// Display scale of the monitor (1 at 100 %); the window and the font grow with it.
float display_scale() {
  const Vector2 s = GetWindowScaleDPI();
  return std::clamp(s.y, 1.0f, 3.0f);
}

// The default size times the display scale, kept within the monitor and clear of a taskbar:
// at most 95 % of its width and 85 % of its height, centred across, and from the top at most
// 6 % of the height down, so the bottom edge stays at or above 91 % of the monitor height (a
// Windows 11 taskbar takes 4.4-7.8 % at 100-175 % scaling; the monitor size includes it).
void fit_window(float scale) {
  const int m = GetCurrentMonitor();
  const int mw = GetMonitorWidth(m), mh = GetMonitorHeight(m);
  if (mw <= 0 || mh <= 0) return;
  const int want_w = static_cast<int>(kWidth * scale), want_h = static_cast<int>(kHeight * scale);
  const int w = std::min(want_w, mw * 95 / 100);
  const int h = std::min(want_h, mh * 85 / 100);
  const Vector2 origin = GetMonitorPosition(m);
  const int x = static_cast<int>(origin.x) + (mw - w) / 2;
  const int y = static_cast<int>(origin.y) + std::min((mh - h) / 2, mh * 6 / 100);
  const Vector2 now = GetWindowPosition();
  if (w == GetScreenWidth() && h == GetScreenHeight() && x == static_cast<int>(now.x) && y == static_cast<int>(now.y))
    return;
  SetWindowSize(w, h);
  SetWindowPosition(x, y);
}

// The frame drawn so far as a PNG, written through the path (no narrow file API).
bool save_screenshot(const fs::path& file) {
  rlDrawRenderBatchActive();
  Image image = LoadImageFromScreen();
  int size = 0;
  unsigned char* png = ExportImageToMemory(image, ".png", &size);
  UnloadImage(image);
  if (!png) return false;
  std::ofstream out(file, std::ios::binary);
  out.write(reinterpret_cast<const char*>(png), size);
  MemFree(png);
  return static_cast<bool>(out);
}

// Why the start button is disabled ("" when it is not).
std::string start_blocked(const AppState& app) {
  if (!app.data_dir) {
    std::string s = "data 폴더를 찾지 못했습니다:";
    for (const fs::path& p : app.data_searched) s += " " + sim::path_utf8(p);
    return s;
  }
  return sim::validate_inputs(app.inputs);
}

// --auto-demo: the setup screen with the initial inputs -> 01_setup.png, start, the progress
// screen in mid-ascent -> 02_progress.png, wait for the result, then the playback paused in
// mid-ascent with the follow camera -> 03_ascent.png, one day after the separation (the end
// of a shorter result) with the whole-Earth camera -> 04_orbit.png, and playing (not paused,
// so the control bar shows the pause button) from a quarter of the orbit part with the
// whole-Earth camera -> 05_playing.png, and the result summary window over the paused playback
// -> 06_summary.png, and at the end 결과 저장 as the button does it (the five CSV files must
// be there, next to the exe). Before all that, main() checks that the font has the
// screen text's glyphs (font_missing_glyphs) and fails the run when it does not.
class AutoDemo {
 public:
  explicit AutoDemo(fs::path out) : out_(std::move(out)) {}

  // Before a frame: true when this frame is to be captured.
  bool capture_next(const AppState& app) {
    switch (step_) {
      case Step::Setup:
      case Step::Ascent:
      case Step::Orbit:
      case Step::Playing:
      case Step::Summary:
        return ++frames_ >= kSettleFrames;  // a few frames for the layout to settle
      case Step::Progress: {
        const sim::MissionProgress& p = app.runner.progress();
        return !app.runner.active() || p.stage.load() >= sim::kStageOrbit ||
               (p.stage.load() == sim::kStageAscent && p.fraction.load() >= 0.5);
      }
      default:
        return false;
    }
  }

  // After the frame is drawn (before EndDrawing): the capture and the next step.
  void after_frame(AppState& app, bool capture) {
    if (capture) {
      const fs::path file = out_ / capture_name();
      if (!save_screenshot(file)) return fail("cannot write " + sim::path_utf8(file));
      std::printf("saved %s\n", sim::path_utf8(file).c_str());
      std::fflush(stdout);
    }
    switch (step_) {
      case Step::Setup:
        if (!capture) break;
        if (const std::string why = start_blocked(app); !why.empty()) return fail("cannot start: " + why);
        start_mission(app);
        step_ = Step::Progress;
        break;
      case Step::Progress:
        if (capture) step_ = Step::Wait;
        break;
      case Step::Wait:
        if (app.runner.active()) break;
        if (!app.run_error.empty()) return fail("mission failed: " + app.run_error);
        if (app.screen != Screen::Playback) return fail("mission did not finish");
        std::printf("mission finished (%.1f s: planning %.1f s, %d planner flights; flight %.1f s; orbit %.1f s)\n",
                    app.run_wall_s, app.result.plan.seconds, app.result.plan.flights, app.result.flight_cpu_s,
                    app.result.orbit_cpu_s);
        show(app, Step::Ascent);
        break;
      case Step::Ascent:
        if (capture) show(app, Step::Orbit);
        break;
      case Step::Orbit:
        if (capture) {
          show(app, Step::Playing);
          app.playback.clock.paused = false;
        }
        break;
      case Step::Playing:
        if (capture && app.playback.clock.paused) return fail("05_playing.png: the playback was not playing");
        if (capture) {
          step_ = Step::Summary;
          frames_ = 0;
          app.playback.clock.paused = true;
          app.show_result = true;
        }
        break;
      case Step::Summary:
        if (!capture) break;
        request_save(app);
        step_ = Step::Save;
        break;
      case Step::Save: {
        if (app.save_countdown > 0) break;  // update() writes the files
        if (app.saved_dir.empty()) return fail("result save failed: " + app.save_message);
        std::uintmax_t total = 0;
        int files = 0;
        for (const char* name : {sim::kCsvSummary, sim::kCsvEvents, sim::kCsvAscent, sim::kCsvOrbit, sim::kCsvDaily}) {
          if (name == std::string(sim::kCsvAscent) && app.result.mode == sim::MissionMode::SatelliteOnly) continue;
          ++files;
          std::error_code ec;
          const std::uintmax_t size = fs::file_size(app.saved_dir / name, ec);
          if (ec || size == 0) return fail(std::string("result save: missing or empty ") + name);
          total += size;
        }
        // the graph images (a blank image of the graph window compresses to a few kB)
        for (const sim::GraphImage& g : sim::graph_images(app.result)) {
          std::error_code ec;
          const std::uintmax_t size = fs::file_size(app.saved_dir / g.file, ec);
          if (ec || size < 10000) return fail(std::string("result save: missing or blank ") + g.file);
          std::printf("saved graph image %s (%ju bytes)\n", g.file, size);
        }
        std::printf("saved results: %s (%d files, %ju bytes)\n", sim::path_utf8(app.saved_dir).c_str(), files, total);
        std::fflush(stdout);
        step_ = Step::Done;
        break;
      }
      case Step::Done:
        break;
    }
  }

  bool finished() const { return step_ == Step::Done; }
  int exit_code() const { return ok_ && finished() ? 0 : 1; }

  // Ends the run with exit code 1 after a message on stderr.
  void fail(const std::string& why) {
    std::fprintf(stderr, "FlightTestSim --auto-demo: %s\n", why.c_str());
    ok_ = false;
    step_ = Step::Done;
  }

 private:
  enum class Step { Setup, Progress, Wait, Ascent, Orbit, Playing, Summary, Save, Done };
  static constexpr int kSettleFrames = 5;

  const char* capture_name() const {
    switch (step_) {
      case Step::Setup:
        return "01_setup.png";
      case Step::Progress:
        return "02_progress.png";
      case Step::Ascent:
        return "03_ascent.png";
      case Step::Orbit:
        return "04_orbit.png";
      case Step::Summary:
        return "06_summary.png";
      default:
        return "05_playing.png";
    }
  }

  // The playback (paused) at the step's moment: mid-ascent, a day after the separation, or a
  // quarter of the orbit part.
  void show(AppState& app, Step step) {
    const sim::Timeline tl = sim::make_timeline(app.result);
    step_ = step;
    frames_ = 0;
    if (step == Step::Ascent && app.result.mode == sim::MissionMode::SatelliteOnly)
      playback_show(app, tl.t_sep, SceneCamera::Earth);  // no ascent: the start of the orbit
    else if (step == Step::Ascent)
      playback_show(app, tl.t_launch + 0.5 * (tl.t_sep - tl.t_launch), SceneCamera::Follow);
    else if (step == Step::Orbit) playback_show(app, std::min(tl.t_sep + 86400.0, tl.t_end), SceneCamera::Earth);
    else playback_show(app, tl.t_sep + 0.25 * (tl.t_end - tl.t_sep), SceneCamera::Earth);
  }

  fs::path out_;
  Step step_ = Step::Setup;
  int frames_ = 0;
  bool ok_ = true;
};

}  // namespace

int main(int argc, char** argv) {
  const std::optional<Options> opt = parse_args(argc, argv);
  if (!opt) {
    report_fatal("명령줄 인자가 잘못되었습니다.\n"
                 "usage: FlightTestSim [--auto-demo <out_dir>] [--rocket A|B] [--days N (0 < N <= 7305)]");
    return 2;
  }

  AppState app;
  const fs::path exe_dir = executable_dir();
  app.exe_dir = exe_dir;
  app.data_dir = sim::find_data_dir(exe_dir);
  app.data_searched = sim::data_dir_candidates(exe_dir);
  sim::apply_rocket_defaults(app.inputs, opt->rocket, app.inputs.kind);
  app.inputs.mode = opt->mode;
  if (opt->days) app.inputs.orbit_days = *opt->days;

  std::optional<AutoDemo> demo;
  if (opt->demo_out) {
    std::error_code ec;
    fs::create_directories(*opt->demo_out, ec);
    demo.emplace(*opt->demo_out);
  }

  // No usable OpenGL 3.3 (no display, no driver, Remote Desktop, a VM without 3D): refuse
  // with exit code 3 before raylib, which would crash. A dialog only when a person started
  // the program; --auto-demo (CI) writes to stderr.
  if (const GlCheck gl = check_opengl33(); !gl.ok) {
    const std::string why =
        "이 PC의 그래픽 드라이버가 OpenGL 3.3을 제공하지 않아 창을 열 수 없습니다.\n"
        "그래픽 드라이버를 최신으로 바꿔 보십시오. 원격 데스크톱이나 3D 가속이 없는 가상 머신에서는 "
        "실행되지 않습니다.\n(GLFW: " + (gl.reason.empty() ? std::string("알 수 없음") : gl.reason) + ")";
    if (demo) std::fprintf(stderr, "FlightTestSim --auto-demo: no OpenGL 3.3: %s\n", gl.reason.c_str());
    else report_fatal(why);
    return 3;
  }

  SetTraceLogLevel(LOG_WARNING);
  // ALWAYS_RUN: raylib would otherwise block in glfwWaitEvents() while minimised (update()
  // and a close request would wait for the restore); the loop below skips drawing instead.
  SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT | FLAG_MSAA_4X_HINT | FLAG_WINDOW_ALWAYS_RUN);
  InitWindow(kWidth, kHeight, kTitle);
  if (!IsWindowReady()) {
    // Rare after check_opengl33() above: raylib 5.5 crashes inside InitWindow (rlglInit
    // through null GL pointers) rather than return here when its window cannot be made.
    report_fatal("창을 열 수 없습니다. 그래픽 드라이버가 OpenGL 3.3을 지원하는지 확인하십시오.\n"
                 "(원격 데스크톱이나 일부 가상 머신에서는 실행되지 않을 수 있습니다.)");
    return 1;
  }
  SetExitKey(KEY_NULL);  // Esc must not close the program while typing
  SetTargetFPS(60);
  const float scale = display_scale();
  fit_window(scale);

  rlImGuiBeginInitImGui();
  ImGui::GetIO().IniFilename = nullptr;  // no imgui.ini next to the program
  ImGui::StyleColorsDark();
  ImGui::GetStyle().ScaleAllSizes(scale);
  app.font_name = load_fonts(app.data_dir, std::round(kFontPx * scale));
  if (demo) std::fprintf(stderr, "FlightTestSim --auto-demo: font: %s\n", app.font_name.c_str());
  rlImGuiEndInitImGui();
  if (demo) {  // a glyph the font lacks shows as "?" on the screen
    const std::vector<char32_t> missing = font_missing_glyphs();
    for (const char32_t c : missing)
      std::fprintf(stderr, "FlightTestSim --auto-demo: font lacks U+%04X\n", static_cast<unsigned>(c));
    if (!missing.empty()) demo->fail("the font lacks glyphs of the screen text");
  }
  ImPlot::CreateContext();

  while (!WindowShouldClose() && !(demo && demo->finished())) {
    update(app);
    if (!sim::window_drawable(GetScreenWidth(), GetScreenHeight()) || IsWindowMinimized()) {
      drop_graph_capture(app);  // nothing is drawn: a pending 결과 저장 goes on without graph images
      PollInputEvents();  // minimised: keep the window responsive, draw nothing
      WaitTime(0.05);
      continue;
    }
    const bool capture = demo && demo->capture_next(app);
    BeginDrawing();
    ClearBackground({22, 24, 28, 255});
    rlImGuiBegin();
    const float top = draw_banner(app);
    switch (app.screen) {
      case Screen::Setup:
        draw_setup(app, top);
        break;
      case Screen::Progress:
        draw_progress(app, top);
        break;
      case Screen::Playback:
        draw_playback(app, top);
        break;
    }
    if (!app.playback.graphs.capture) draw_info_window(app);  // nothing over the graphs while they are captured
    rlImGuiEnd();
    capture_graph(app);  // before the auto-demo's capture: it sees the frame as drawn
    if (demo) demo->after_frame(app, capture);
    EndDrawing();
  }

  const int code = demo ? demo->exit_code() : 0;
  unload_scene();  // GPU resources, while the GL context lives
  ImPlot::DestroyContext();
  rlImGuiShutdown();
  CloseWindow();
  return code;  // app's destructor cancels and joins a running computation
}
