#pragma once
// Scenario JSON (satellite-only mode) -> OrbitScenario.
#include <nlohmann/json.hpp>

#include "fts/orbit_mission.hpp"

namespace fts {

// Throws std::invalid_argument naming the offending JSON field.
OrbitScenario scenario_from_json(const nlohmann::json& j);

// The example scenario: 600 km circular, 51.6 deg, 20 years.
nlohmann::json example_scenario_json();

}  // namespace fts
