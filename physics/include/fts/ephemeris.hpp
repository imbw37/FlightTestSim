#pragma once
#include "fts/time_frames.hpp"
#include "fts/vec3.hpp"

namespace fts {

// Analytic Sun/Moon positions (ECI equatorial, m) and Earth-rotation clock
// quantities. t is seconds since the start of the simulation. See decision 0003.
class Ephemeris {
 public:
  explicit Ephemeris(const WorldEpoch& epoch);

  double sun_ecliptic_lon(double t) const;
  Vec3 sun_position(double t) const;
  Vec3 moon_position(double t) const;
  double earth_rotation_angle(double t) const;
  // Continuous day of year (decision 0002 2.4).
  double day_of_year(double t) const;
  // Greenwich solar time in seconds, [0, 86400).
  double greenwich_solar_seconds(double t) const;
  const WorldEpoch& epoch() const { return epoch_; }

 private:
  WorldEpoch epoch_;
};

}  // namespace fts
