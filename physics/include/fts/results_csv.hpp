#pragma once
// CSV writers for orbit results. Numbers use "%.17g"; '\n' line endings.
#include <ostream>
#include <vector>

#include "fts/orbit_mission.hpp"

namespace fts {

void write_daily_csv(const std::vector<DailyMean>&, std::ostream&);
void write_snapshots_csv(const std::vector<Snapshot>&, std::ostream&);

}  // namespace fts
