#pragma once
// The one world of a mission (launch date, site, solar activity): the pre-launch planner, the
// guided flight and the hand-over to the orbit run all use the d3::World built from this.
#include <filesystem>

#include "fts/sim/mission_types.hpp"
#include "world.hpp"  // d3::WorldConfig

namespace fts::sim {

fts::d3::WorldConfig world_config(const MissionInputs& in, const std::filesystem::path& gravity_file);

}  // namespace fts::sim
