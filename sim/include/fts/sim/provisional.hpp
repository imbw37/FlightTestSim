#pragma once
// Provisional flight configuration of the demo (plan Global Constraints table).
#include <filesystem>
#include <string>
#include <vector>

#include "fts/sim/mission_types.hpp"
#include "flight.hpp"  // d3::FlightConfig, d3::World

namespace fts::sim {

// Vehicle target for the launch direction: altitude = circular target (perigee for an
// ellipse), inclination, speed = circular speed at r = 6,378,137 m + altitude.
fts::d3::FlightConfig provisional_flight_config(const MissionInputs& in, const fts::d3::World& world);
fts::d3::WorldConfig world_config(const MissionInputs& in, const std::filesystem::path& gravity_file);

struct ProvisionalValue {
  std::string name, a, b;
};
const std::vector<ProvisionalValue>& provisional_table();

}  // namespace fts::sim
