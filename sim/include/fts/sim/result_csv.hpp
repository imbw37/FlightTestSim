#pragma once
// CSV export of a mission result ("결과 저장"): five UTF-8 files with a byte-order mark and
// Korean headers with units, written into one folder:
//   summary.csv      inputs and results (항목, 값, 단위)
//   events.csv       the event list
//   ascent.csv       the 10 Hz ascent history (states %.17g)
//   orbit.csv        the orbit run's snapshots (states %.17g)
//   orbit_daily.csv  the orbit run's daily means
// File and folder names are ASCII (no code-page issue on Windows); the contents are Korean.
// Paths stay std::filesystem::path to the file streams (Hangul folders on Windows). The files
// hold no user, machine or account names.
#include <filesystem>
#include <string>

#include "fts/sim/mission.hpp"

namespace fts::sim {

inline constexpr const char* kCsvSummary = "summary.csv";
inline constexpr const char* kCsvEvents = "events.csv";
inline constexpr const char* kCsvAscent = "ascent.csv";
inline constexpr const char* kCsvOrbit = "orbit.csv";
inline constexpr const char* kCsvDaily = "orbit_daily.csv";

// Creates `dir` (and its parents) and writes the files. Returns "" or a Korean error message.
std::string write_result_csv(const MissionResult& r, const MissionInputs& in, const std::filesystem::path& dir);

// Folder name of a save at a local time: "result_YYYYMMDD_HHMMSS".
std::string result_folder_name(int year, int month, int day, int hour, int minute, int second);

}  // namespace fts::sim
