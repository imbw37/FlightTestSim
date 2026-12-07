#include <doctest/doctest.h>

#include <sstream>
#include <string>
#include <vector>

#include "fts/results_csv.hpp"

using namespace fts;

TEST_CASE("csv headers") {
  std::ostringstream a, b;
  write_daily_csv({}, a);
  write_snapshots_csv({}, b);
  CHECK(a.str() == "day,mean_alt_km,perigee_alt_km,apogee_alt_km,a_km,e,i_deg,raan_deg,f107\n");
  CHECK(b.str() == "t_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps\n");
}

TEST_CASE("csv rows use %.17g") {
  std::ostringstream b;
  Snapshot s{1.5, State6{{1, 2, 3}, {4, 5, 6}}};
  write_snapshots_csv({s}, b);
  CHECK(b.str() == "t_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps\n1.5,1,2,3,4,5,6\n");
}
