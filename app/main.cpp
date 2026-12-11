// FlightTestSim demo prototype: the window, the screen switching (design 8) and the auto-demo
// mode that computes with fixed inputs, captures the screens and exits (design 10).
//
//   FlightTestSim [--auto-demo <out_dir>] [--rocket A|B] [--days N]
//
// --rocket and --days set the initial inputs (payload default of the rocket, orbit days).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <system_error>
#include <utility>

#include "app_state.hpp"
#include "fts/sim/app_logic.hpp"
#include "fts/sim/ranges.hpp"
#include "imgui.h"
#include "implot.h"
#include "paths.hpp"
#include "raylib.h"
#include "rlImGui.h"
#include "rlgl.h"
#include "ui_common.hpp"

namespace fs = std::filesystem;
using namespace fts;
using namespace fts::app;

namespace {

constexpr int kWidth = 1600, kHeight = 900;  // at 100 % display scale
constexpr float kFontPx = 18.0f;
constexpr const char* kTitle = "FlightTestSim 시연판";

struct Options {
  std::optional<fs::path> demo_out;
  sim::RocketId rocket = sim::RocketId::A;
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

// The default size times the display scale, kept within the monitor.
void fit_window(float scale) {
  const int m = GetCurrentMonitor();
  const int mw = GetMonitorWidth(m), mh = GetMonitorHeight(m);
  if (mw <= 0 || mh <= 0) return;
  const int want_w = static_cast<int>(kWidth * scale), want_h = static_cast<int>(kHeight * scale);
  const int w = want_w <= mw ? want_w : mw * 95 / 100;
  const int h = want_h <= mh ? want_h : mh * 90 / 100;
  if (w == GetScreenWidth() && h == GetScreenHeight()) return;
  SetWindowSize(w, h);
  const Vector2 origin = GetMonitorPosition(m);
  SetWindowPosition(static_cast<int>(origin.x) + (mw - w) / 2, static_cast<int>(origin.y) + (mh - h) / 2);
}

// Placeholder until the 3D playback screen: the insertion orbit and a way back.
void draw_playback(AppState& app, float top) {
  if (begin_screen("##playback", top)) {
    const sim::InsertionSummary& ins = app.result.insertion;
    ImGui::SeparatorText("재생");
    if (ins.reached_orbit)
      ImGui::Text("투입 궤도: 근지점 %.1f km × 원지점 %.1f km, 경사각 %.2f°", ins.perigee_km, ins.apogee_km,
                  ins.incl_deg);
    else
      error_text("궤도에 들어가지 못했습니다(목표 미달).");
    if (ins.reached_orbit && !ins.target_met) error_text("목표 미달");
    if (app.result.cancelled) ImGui::TextUnformatted("궤도 계산을 도중에 취소한 결과입니다.");
    ImGui::TextUnformatted("3D 재생 화면은 준비 중입니다.");
    ImGui::Spacing();
    if (ImGui::Button("설정으로")) back_to_setup(app);
  }
  end_screen();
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
// screen in mid-ascent -> 02_progress.png, then wait for the result. The playback captures
// (03_ascent.png, 04_orbit.png) come with the 3D playback screen.
class AutoDemo {
 public:
  explicit AutoDemo(fs::path out) : out_(std::move(out)) {}

  // Before a frame: true when this frame is to be captured.
  bool capture_next(const AppState& app) {
    switch (step_) {
      case Step::Setup:
        return ++frames_ >= kSettleFrames;  // a few frames for the tables to settle
      case Step::Progress: {
        const sim::MissionProgress& p = app.runner.progress();
        return !app.runner.active() || p.stage.load() >= 2 || (p.stage.load() == 1 && p.fraction.load() >= 0.5);
      }
      default:
        return false;
    }
  }

  // After the frame is drawn (before EndDrawing): the capture and the next step.
  void after_frame(AppState& app, bool capture) {
    if (capture) {
      const fs::path file = out_ / (step_ == Step::Setup ? "01_setup.png" : "02_progress.png");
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
        std::printf("mission finished (%.1f s)\n", app.run_wall_s);
        step_ = Step::Done;
        break;
      case Step::Done:
        break;
    }
  }

  bool finished() const { return step_ == Step::Done; }
  int exit_code() const { return ok_ && finished() ? 0 : 1; }

 private:
  enum class Step { Setup, Progress, Wait, Done };
  static constexpr int kSettleFrames = 5;

  void fail(const std::string& why) {
    std::fprintf(stderr, "FlightTestSim --auto-demo: %s\n", why.c_str());
    ok_ = false;
    step_ = Step::Done;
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
    std::fprintf(stderr, "usage: FlightTestSim [--auto-demo <out_dir>] [--rocket A|B] [--days N (0 < N <= 7305)]\n");
    return 2;
  }

  AppState app;
  const fs::path exe_dir = executable_dir();
  app.data_dir = sim::find_data_dir(exe_dir);
  app.data_searched = sim::data_dir_candidates(exe_dir);
  sim::apply_rocket_defaults(app.inputs, opt->rocket, app.inputs.kind);
  if (opt->days) app.inputs.orbit_days = *opt->days;

  std::optional<AutoDemo> demo;
  if (opt->demo_out) {
    std::error_code ec;
    fs::create_directories(*opt->demo_out, ec);
    demo.emplace(*opt->demo_out);
  }

  SetTraceLogLevel(LOG_WARNING);
  SetConfigFlags(FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT | FLAG_MSAA_4X_HINT);
  InitWindow(kWidth, kHeight, kTitle);
  if (!IsWindowReady()) {
    std::fprintf(stderr, "FlightTestSim: cannot open a window\n");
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
  rlImGuiEndInitImGui();
  ImPlot::CreateContext();

  while (!WindowShouldClose() && !(demo && demo->finished())) {
    update(app);
    if (!sim::window_drawable(GetScreenWidth(), GetScreenHeight()) || IsWindowMinimized()) {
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
    draw_info_window(app);
    rlImGuiEnd();
    if (demo) demo->after_frame(app, capture);
    EndDrawing();
  }

  const int code = demo ? demo->exit_code() : 0;
  ImPlot::DestroyContext();
  rlImGuiShutdown();
  CloseWindow();
  return code;  // app's destructor cancels and joins a running computation
}
