#pragma once
// Screen-independent logic of the demo app (plan Task 6): the data folder search, the window
// check, the setup screen's payload defaults and the progress screen's time estimate. Kept in
// fts_sim so that fts_sim_tests can test it; app/ only draws.
//
// Paths stay std::filesystem::path from the exe location to the file streams: the exe path of
// a Korean user often holds Hangul (C:\Users\<한글>\Downloads\...), which a narrow-string
// round trip would break on Windows.
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "fts/sim/mission_types.hpp"

namespace fts::sim {

// Data folder candidates in search order: <exe_dir>/data, <exe_dir>/../data, <cwd>/data,
// lexically normalised, without repeats. An empty exe_dir (exe location unknown) or cwd is
// skipped.
std::vector<std::filesystem::path> data_dir_candidates(const std::filesystem::path& exe_dir,
                                                       const std::filesystem::path& cwd);
// The first candidate that holds gravity/EGM2008_120.gfc; nullopt when none does. Never throws.
std::optional<std::filesystem::path> find_data_dir(const std::filesystem::path& exe_dir,
                                                   const std::filesystem::path& cwd);
// The same with cwd = the current working directory (skipped when it cannot be read).
std::vector<std::filesystem::path> data_dir_candidates(const std::filesystem::path& exe_dir);
std::optional<std::filesystem::path> find_data_dir(const std::filesystem::path& exe_dir);

// UTF-8 text of a path for messages (the screen text is UTF-8; on Windows path::string()
// would give the ANSI code page).
std::string path_utf8(const std::filesystem::path& p);
// A path from UTF-8 text (the screen's text), keeping Hangul on Windows.
std::filesystem::path utf8_path(const std::string& s);

// The program's command line (app/main.cpp), arguments in UTF-8 (app/paths.cpp reads them so
// on Windows): FlightTestSim [--auto-demo <out_dir>] [--rocket A|B] [--mode launch|satellite]
// [--days N]. ok false: a wrong argument, `usage` says what is accepted. auto_demo: --auto-demo
// appears anywhere (a wrong command line of an auto-demo run goes to stderr, not a dialog).
struct CommandLine {
  bool ok = true, auto_demo = false;
  std::optional<std::filesystem::path> demo_out;
  RocketId rocket = RocketId::A;
  MissionMode mode = MissionMode::Launch;
  std::optional<double> days;
  std::string usage;
};
CommandLine parse_command_line(const std::vector<std::string>& args);

// Settings files (settings_json.hpp) in the folder next to the program: <name>.json.
// Empty when `name` may be a file name; otherwise why not, in Korean: empty or blank, longer
// than 200 bytes, a character Windows does not allow (\ / : * ? " < > | or a control
// character), or a dot or a space at the end.
std::string check_settings_name(const std::string& name);
// The names (UTF-8, without ".json") of the settings files in `dir`, sorted; empty when there is
// no such folder.
std::vector<std::string> list_settings(const std::filesystem::path& dir);

// False for a minimised (zero-size) window: drawing is skipped.
bool window_drawable(int w, int h);

// Sets the rocket and the kind of target and the payload default for them (design 8.1):
// A 300 kg; B 5,000 kg for a circular target, 1,500 kg for an elliptical one (GTO). A change of
// rocket also proposes the gust base altitude where that rocket's gust case was worst (decision
// 0006 section 5): A 8 km, B 6 km.
void apply_rocket_defaults(MissionInputs& in, RocketId rocket, TargetKind kind);

// Remaining time (maximum) = elapsed x (1 - fraction) / fraction [s]; nullopt while
// fraction <= 0.
std::optional<double> remaining_time_s(double elapsed_s, double fraction);

// Whole seconds (rounded down) as "m:ss", from one hour "h:mm:ss"; below zero "0:00".
std::string clock_text(double seconds);

// The inclinations reachable from a launch latitude, |lat| <= i <= 180 - |lat|, rounded inwards
// to the 0.1 deg the screen shows (minimum up, maximum down): a value read off the line is
// accepted by check_mission_inputs (mission.hpp). Never empty for |lat| < 90.
struct InclinationRange {
  double min_deg, max_deg;
};
InclinationRange shown_inclination_range(double site_lat_deg);
// "35.0° ~ 145.0°" (the setup screen's line and check_mission_inputs' message).
std::string inclination_range_text(double site_lat_deg);

// Code points outside ASCII and Hangul that the screen texts use (string literals of app/ and
// sim/src/). sim/tests/test_ui_text.cpp fails on a literal with a code point that is neither
// here nor Hangul; the --auto-demo mode checks that the loaded font has a glyph for each (a
// missing glyph shows as "?"). Add a symbol here before using it in a text, and make sure the
// font's glyph ranges (app/ui_common.cpp) cover it.
inline constexpr char32_t kUiSymbols[] = {
    0x00B0,  // ° degree
    0x00B2,  // ² superscript two (m²/kg)
    0x00B7,  // · middle dot
    0x00D7,  // × multiplication (speed ×10, 250 × 35,786 km)
    0x00F7,  // ÷ division
    0x03B6,  // ζ (provisional table)
    0x03B8,  // θ
    0x03BA,  // κ
    0x03C4,  // τ
    0x2014,  // — em dash
    0x2026,  // … ellipsis
    0x221E,  // ∞ (escape orbit)
    0x2265,  // ≥
    0x25B6,  // ▶ play
};
// Hangul as ImGui's Korean glyph range has it: compatibility jamo U+3131..U+3163 and the
// syllables U+AC00..U+D7A3.
constexpr bool is_ui_hangul(char32_t c) { return (c >= 0x3131 && c <= 0x3163) || (c >= 0xAC00 && c <= 0xD7A3); }

}  // namespace fts::sim
