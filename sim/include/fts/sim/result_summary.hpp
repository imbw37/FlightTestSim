#pragma once
// The result summary of a mission (stage-3 plan, 3-2) as text: the outcome sentences, the
// target-vs-achieved table and the plan's numbers. The screen and the CSV export both show these
// strings, formatted from the computed values (no value is derived again here).
#include <string>
#include <vector>

#include "fts/sim/mission.hpp"

namespace fts::sim {

struct OutcomeText {
  bool success = false;            // the guidance reached the target and the three criteria hold
  std::string headline;            // one sentence
  std::vector<std::string> notes;  // further lines (last stage not ignited, reentry, shortage, ...)
};
// Distinct text for every end: reached, reached outside the criteria, propellant depleted (with
// the orbit the satellite was left in), guidance failure (with its reasons), ground contact,
// non-finite state, plan failure or another error (error_ko), cancel.
OutcomeText outcome_text(const MissionResult& r);

struct SummaryRow {
  std::string name, target, achieved, diff, verdict;  // verdict "기준 안" / "기준 밖" / ""
};
// a, e, i (with the differences and the criteria), perigee and apogee altitude. Empty when the
// ascent gave no orbit state, and in the satellite-only mode (no target).
std::vector<SummaryRow> element_rows(const MissionResult& r);

struct ValueRow {
  std::string name, value;
};
// Remaining propellant, the plan's numbers and the computation times (satellite-only mode: the
// orbit run's time only).
std::vector<ValueRow> plan_rows(const MissionResult& r);

// " (지표 아래: 궤도가 지구와 만남)" after a negative perigee altitude, else empty (a failed
// flight's orbit can have its perigee thousands of km below the surface).
std::string below_surface_note(double perigee_km);

// The switched-on disturbances of the inputs in one line ("꺼짐" when none), for the result
// summary and summary.csv.
std::string disturbance_text(const DisturbanceInputs& d);

}  // namespace fts::sim
