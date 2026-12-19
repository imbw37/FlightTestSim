#pragma once
// Contents of the playback screen's information column and graph section (design 8.3): the
// vehicle's or the satellite's readouts, the insertion orbit against the target, the event
// list and the ImPlot graphs. ImGui/ImPlot drawing only, into the window the caller opened
// (ui_playback.cpp owns the layout); the values come from fts/sim/readouts.hpp.
#include <string>

#include "app_state.hpp"
#include "fts/sim/playback.hpp"

namespace fts::app {

// "T+ 523.4 s" up to the separation, "T+ 12일 03:04:05" after it.
// "T+ 123.4 s" up to the separation, "T+ 1일 02:03:04" after it; orbit_format: the latter also
// at the separation itself (the playback header, whose phase is the orbit from t_sep on).
std::string time_text(const sim::Timeline& tl, double t, bool orbit_format = false);

// The readouts of the phase at the playback time (ascent: FlightReadout; orbit: OrbitReadout),
// the insertion-vs-target table from the separation on, and the event list filling the
// height left (at least 4 rows: below that the column scrolls). Clicking an event seeks the
// clock to it.
void info_details(PlaybackState& pb, const sim::MissionResult& r, const sim::MissionInputs& in);

// The graph section: a header row (open/close, the graph set) and, while open, the ascent's
// altitude, speed and dynamic pressure against flight time, or the orbit's daily mean
// altitude and F10.7 against days since the separation, filling the rest of the window. A
// vertical line marks the playback time on the graphs of the current phase.
void graph_section(PlaybackState& pb, const sim::MissionResult& r);

// The outcome sentences of the result (fts/sim/result_summary.hpp) and the buttons 결과 요약
// (opens the summary window) and 결과 저장 (CSV files, save_result).
void outcome_lines(AppState& app);
// The result summary window while app.show_result: outcome, target vs achieved with the
// differences and the criteria, remaining propellant, the plan's numbers, computation times.
void result_summary_window(AppState& app);

}  // namespace fts::app
