#include "fts/sim/world_config.hpp"

#include <numbers>

namespace fts::sim {

namespace {
constexpr double kDeg = std::numbers::pi / 180.0;  // as the D4 experiment's world (missions.cpp)
}  // namespace

fts::d3::WorldConfig world_config(const MissionInputs& in, const std::filesystem::path& gravity_file) {
  fts::d3::WorldConfig c;
  c.site.lat = in.site_lat_deg * kDeg;
  c.site.lon = in.site_lon_deg * kDeg;
  c.month = in.month;
  c.day = in.day;
  c.local_solar_hour = in.local_solar_hour;
  c.solar = in.solar;
  c.gravity_file = gravity_file;
  return c;
}

}  // namespace fts::sim
