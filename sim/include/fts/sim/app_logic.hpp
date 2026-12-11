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

// False for a minimised (zero-size) window: drawing is skipped.
bool window_drawable(int w, int h);

// Sets the rocket and the kind of target and the payload default for them (design 8.1):
// A 300 kg; B 5,000 kg for a circular target, 1,500 kg for an elliptical one (GTO).
void apply_rocket_defaults(MissionInputs& in, RocketId rocket, TargetKind kind);

// Remaining time (maximum) = elapsed x (1 - fraction) / fraction [s]; nullopt while
// fraction <= 0.
std::optional<double> remaining_time_s(double elapsed_s, double fraction);

// Whole seconds (rounded down) as "m:ss", from one hour "h:mm:ss"; below zero "0:00".
std::string clock_text(double seconds);

}  // namespace fts::sim
