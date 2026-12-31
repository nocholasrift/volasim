#include <doctest.h>

#include <drone_id.h>

TEST_CASE("a drone id is a whole non-negative integer") {
  CHECK(volasim::parseDroneId("0") == 0U);
  CHECK(volasim::parseDroneId("12") == 12U);
  CHECK(volasim::parseDroneId("4294967295") == 4294967295U);
}

TEST_CASE("anything else is refused rather than picking another drone") {
  CHECK_FALSE(volasim::parseDroneId(""));
  CHECK_FALSE(volasim::parseDroneId("1abc"));  // stoul would take this as 1
  CHECK_FALSE(volasim::parseDroneId("-1"));
  CHECK_FALSE(volasim::parseDroneId(" 1"));
  CHECK_FALSE(volasim::parseDroneId("1.5"));
  // one past UINT32_MAX: narrowing a stoul result would wrap it to drone 0
  CHECK_FALSE(volasim::parseDroneId("4294967296"));
}
