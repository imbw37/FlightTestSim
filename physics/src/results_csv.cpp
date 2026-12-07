#include "fts/results_csv.hpp"

#include <cstdio>
#include <string>

namespace fts {
namespace {

void put(std::ostream& os, double v, char sep) {
  char buf[64];
  std::snprintf(buf, sizeof buf, "%.17g", v);
  os << buf << sep;
}

}  // namespace

void write_daily_csv(const std::vector<DailyMean>& rows, std::ostream& os) {
  os << "day,mean_alt_km,perigee_alt_km,apogee_alt_km,a_km,e,i_deg,raan_deg,f107\n";
  for (const auto& d : rows) {
    os << d.day << ',';
    put(os, d.mean_alt_km, ',');
    put(os, d.perigee_alt_km, ',');
    put(os, d.apogee_alt_km, ',');
    put(os, d.a_km, ',');
    put(os, d.e, ',');
    put(os, d.i_deg, ',');
    put(os, d.raan_deg, ',');
    put(os, d.f107, '\n');
  }
}

void write_snapshots_csv(const std::vector<Snapshot>& rows, std::ostream& os) {
  os << "t_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps\n";
  for (const auto& s : rows) {
    put(os, s.t, ',');
    put(os, s.s.r.x, ',');
    put(os, s.s.r.y, ',');
    put(os, s.s.r.z, ',');
    put(os, s.s.v.x, ',');
    put(os, s.s.v.y, ',');
    put(os, s.s.v.z, '\n');
  }
}

}  // namespace fts
