#pragma once
// The setup screen's inputs as a settings file (JSON, design 4.1), saved and loaded by the
// screen. Every field of MissionInputs is written; numbers keep every digit, so a saved and
// loaded setting runs the same computation.
#include <optional>
#include <string>

#include "fts/sim/mission_types.hpp"

namespace fts::sim {

inline constexpr int kSettingsFormat = 1;

// The inputs as a JSON object: "format": kSettingsFormat and one key per field.
std::string settings_to_json(const MissionInputs& in);

// The inputs of a settings file, or nullopt with the reason in Korean (*error_ko, when given):
// the text is not a JSON object, the format number is unknown, a key is missing or unknown, a
// value has the wrong type or an unknown name, or the inputs could not start a mission
// (validate_inputs).
std::optional<MissionInputs> settings_from_json(const std::string& text, std::string* error_ko);

}  // namespace fts::sim
