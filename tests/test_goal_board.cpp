#include <doctest.h>

#include <volasim/simulation/goal_board.h>

#include <cstdint>
#include <limits>

TEST_CASE("a drone has no goal until one is set") {
  GoalBoard board;
  CHECK_FALSE(board.current(0));
  CHECK(board.all().empty());
  CHECK(board.takeChanged().empty());
}

TEST_CASE("each goal gets the next seq for its drone, starting at 1") {
  GoalBoard board;
  CHECK(board.set(0, {1.F, 2.F, 3.F, 0.5F}) == 1);
  CHECK(board.set(0, {4.F, 5.F, 6.F, 0.F}) == 2);

  // seq is per drone: another drone's goals don't advance this one's
  CHECK(board.set(1, {0.F, 0.F, 1.F, 0.F}) == 1);
  CHECK(board.set(0, {7.F, 8.F, 9.F, 0.F}) == 3);

  const auto goal = board.current(0);
  REQUIRE(goal);
  CHECK(goal->drone_id == 0);
  CHECK(goal->seq == 3);
  CHECK(goal->pose.x == doctest::Approx(7.F));
  CHECK(goal->pose.z == doctest::Approx(9.F));
}

TEST_CASE("a board can start its seqs anywhere") {
  // The sim starts from the clock, so a node that outlives a sim restart
  // doesn't see the new run's first goal as one it has already handled.
  GoalBoard board(1000);
  CHECK(board.set(0, {1.F, 2.F, 3.F, 0.F}) == 1000);
  CHECK(board.set(0, {1.F, 2.F, 4.F, 0.F}) == 1001);
  CHECK(board.set(1, {0.F, 0.F, 1.F, 0.F}) == 1000);

  // 0 marks "no goal yet", so it can't be a first seq
  GoalBoard zero(0);
  CHECK(zero.set(0, {}) == 1);
  CHECK(zero.set(0, {}) == 2);
}

TEST_CASE("each run of the sim starts its seqs past the last run's") {
  const std::uint64_t first = GoalBoard::firstSeqFromClock();
  CHECK(first > 1);
  CHECK(GoalBoard::firstSeqFromClock() >= first);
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

TEST_CASE("setting the same pose again is still a new goal") {
  // A consumer acts on a seq change, so re-sending the same goal has to be
  // distinguishable from the periodic resend of the current one.
  GoalBoard      board;
  const GoalPose pose{1.F, 1.F, 1.F, 0.F};
  CHECK(board.set(0, pose) == 1);
  CHECK(board.set(0, pose) == 2);
}

TEST_CASE("changed goals are reported once, newest per drone") {
  GoalBoard board;
  board.set(0, {1.F, 0.F, 0.F, 0.F});
  board.set(0, {2.F, 0.F, 0.F, 0.F});
  board.set(1, {3.F, 0.F, 0.F, 0.F});

  const auto changed = board.takeChanged();
  REQUIRE(changed.size() == 2);
  CHECK(changed[0].drone_id == 0);
  CHECK(changed[0].seq == 2);
  CHECK(changed[0].pose.x == doctest::Approx(2.F));
  CHECK(changed[1].drone_id == 1);

  CHECK(board.takeChanged().empty());

  // taking the changes doesn't forget the goals: they are still resent
  CHECK(board.all().size() == 2);
}
