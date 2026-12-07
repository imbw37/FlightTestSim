#include <doctest/doctest.h>
#include "fts/vec3.hpp"
#include "fts/constants.hpp"

TEST_CASE("vec3 basics") {
  fts::Vec3 a{1, 2, 3}, b{4, 5, 6};
  CHECK(fts::dot(a, b) == 32.0);
  CHECK(fts::cross(a, b).x == -3.0);  CHECK(fts::cross(a, b).y == 6.0);  CHECK(fts::cross(a, b).z == -3.0);
  CHECK(fts::norm(fts::Vec3{3, 4, 0}) == 5.0);
  CHECK((2.0 * a - b).z == 0.0);
}

TEST_CASE("vec3 operators and normalized") {
  fts::Vec3 a{1, 2, 3};
  a += fts::Vec3{1, 1, 1};
  a -= fts::Vec3{0, 1, 0};
  CHECK(a.x == 2.0); CHECK(a.y == 2.0); CHECK(a.z == 4.0);
  CHECK((-a).z == -4.0);
  CHECK((a / 2.0).z == 2.0);
  CHECK((a * 2.0).x == 4.0);
  CHECK(fts::norm(fts::normalized(fts::Vec3{0, 3, 4})) == doctest::Approx(1.0));
}

TEST_CASE("constants") {
  CHECK(fts::c::DEG * 180.0 == doctest::Approx(fts::c::PI));
  CHECK(fts::c::OBLIQUITY_RAD == doctest::Approx(0.409092600));
  CHECK(fts::c::GM_EARTH == 3.986004415e14);
}
