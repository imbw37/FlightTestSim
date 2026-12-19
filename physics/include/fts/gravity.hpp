#pragma once
#include <cstddef>
#include <filesystem>
#include <iosfwd>
#include <vector>

#include "fts/vec3.hpp"

namespace fts {

// EGM2008 spherical-harmonic gravity field (Cunningham V/W recursion in
// Cartesian coordinates, no pole singularity). Immutable after construction;
// accel_ecef/potential are const and thread-compatible.
class GravityField {
 public:
  // The path stays a std::filesystem::path to the file stream (non-ASCII folders on Windows).
  static GravityField load_gfc(const std::filesystem::path& path, int nmax);
  static GravityField parse_gfc(std::istream& in, int nmax);

  int max_degree() const { return nmax_; }
  // Number of valid `gfc` coefficient lines the parser read (including any above
  // nmax); lets tests detect a truncated data file.
  std::size_t parsed_lines() const { return parsed_lines_; }
  // Acceleration [m/s^2] at an ECEF position [m].
  Vec3 accel_ecef(const Vec3& r_ecef, int degree) const;
  // Gravitational potential U [m^2/s^2] (positive).
  double potential(const Vec3& r_ecef, int degree) const;

 private:
  GravityField() = default;
  size_t idx(int n, int m) const { return static_cast<size_t>(n) * (nmax_ + 1) + m; }
  void fill_vw(const Vec3& r, int degree, std::vector<double>& V, std::vector<double>& W) const;

  int nmax_ = 0;
  std::size_t parsed_lines_ = 0;
  std::vector<double> C_, S_;  // unnormalized, (nmax+1)^2 row-major by n
};

}  // namespace fts
