#pragma once
// Parts shared by the screens: the Korean font, the banner on top of every screen with its
// 정보 button, the information window, and the full-width window under the banner.
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "imgui.h"

namespace fts::app {

struct AppState;

// Adds the screen font to the ImGui atlas (between rlImGuiBeginInitImGui and
// rlImGuiEndInitImGui), size in pixels. Tried in order, the first that loads is used:
//   1. <data>/fonts/NotoSansKR-Regular.otf (the release zip carries it)
//   2. C:\Windows\Fonts\malgun.ttf (Windows)
//   3. /usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc, face 1 = KR (Linux)
//   4. ImGui's default font (no Hangul)
// Returns the name of the font used.
std::string load_fonts(const std::optional<std::filesystem::path>& data_dir, float size_px);

// The code points of sim::kUiSymbols and a few Hangul syllables for which the loaded font has
// no glyph of its own (ImGui would draw its fallback, "?"); empty when all are there.
std::vector<char32_t> font_missing_glyphs();

// The banner "시연판 — ..." across the top with the 정보 button; returns its height [px].
float draw_banner(AppState& app);
// The information window (state of the program, NRLMSISE-00 notice) while app.show_info.
void draw_info_window(AppState& app);

// A borderless window filling the display below the banner. Always pair with end_screen().
bool begin_screen(const char* id, float top);
void end_screen();

// Red text (validation messages, errors), wrapped to the window.
void error_text(const std::string& text);

}  // namespace fts::app
