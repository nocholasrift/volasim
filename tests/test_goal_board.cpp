#include <doctest.h>

#include <volasim/simulation/goal_board.h>

#include <limits>

TEST_CASE("a drone has no goal until one is set") {
  GoalBoard board;
  CHECK_FALSE(board.current(0));
  CHECK(board.all().empty());
  CHECK(board.takeChanged().empty());
}

TEST_CASE("a new goal replaces the drone's current one") {
  GoalBoard board;
  board.set(0, {1.F, 2.F, 3.F, 0.5F});
  board.set(0, {7.F, 8.F, 9.F, 0.F});

  // goals are per drone: another drone's goal doesn't touch this one's
  board.set(1, {0.F, 0.F, 1.F, 0.F});

  const auto goal = board.current(0);
  REQUIRE(goal);
  CHECK(goal->drone_id == 0);
  CHECK(goal->pose.x == doctest::Approx(7.F));
  CHECK(goal->pose.z == doctest::Approx(9.F));
  CHECK(goal->pose.yaw == doctest::Approx(0.F));

  const auto other = board.current(1);
  REQUIRE(other);
  CHECK(other->drone_id == 1);
  CHECK(other->pose.z == doctest::Approx(1.F));
}

TEST_CASE("only a goal with every field finite is accepted") {
  CHECK(isFinite({1.F, 2.F, 3.F, 0.5F}));

  const float nan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  CHECK_FALSE(isFinite({nan, 0.F, 0.F, 0.F}));
  CHECK_FALSE(isFinite({0.F, inf, 0.F, 0.F}));
  CHECK_FALSE(isFinite({0.F, 0.F, -inf, 0.F}));
  CHECK_FALSE(isFinite({0.F, 0.F, 0.F, nan}));
}

TEST_CASE("changed goals are reported once, newest per drone") {
  GoalBoard board;
  board.set(0, {1.F, 0.F, 0.F, 0.F});
  board.set(0, {2.F, 0.F, 0.F, 0.F});
  board.set(1, {3.F, 0.F, 0.F, 0.F});

  const auto changed = board.takeChanged();
  REQUIRE(changed.size() == 2);
  CHECK(changed[0].drone_id == 0);
  CHECK(changed[0].pose.x == doctest::Approx(2.F));
  CHECK(changed[1].drone_id == 1);

  CHECK(board.takeChanged().empty());

  // taking the changes doesn't forget the goals: they are still resent
  CHECK(board.all().size() == 2);
}
