#include <doctest.h>

#include <volasim/simulation/command_watchdog.h>

#include <chrono>

namespace {

using Clock = CommandWatchdog::Clock;
using std::chrono::milliseconds;

const Clock::time_point kStart{};

}  // namespace

TEST_CASE("a drone is stale until its first command") {
  CommandWatchdog watchdog(milliseconds(250));
  watchdog.track(0);

  CHECK(watchdog.stale(0));
  CHECK_FALSE(watchdog.everCommanded(0));

  // starting stale is not a transition: nothing has changed yet
  CHECK(watchdog.update(kStart).empty());
}

TEST_CASE("a command brings a drone back, and silence cuts it again") {
  CommandWatchdog watchdog(milliseconds(250));
  watchdog.track(0);

  REQUIRE(watchdog.received(0, kStart));
  auto changes = watchdog.update(kStart + milliseconds(10));
  REQUIRE(changes.size() == 1);
  CHECK(changes[0].drone_id == 0);
  CHECK_FALSE(changes[0].stale);
  CHECK_FALSE(watchdog.stale(0));
  CHECK(watchdog.everCommanded(0));

  // exactly at the timeout is still fresh
  CHECK(watchdog.update(kStart + milliseconds(250)).empty());

  changes = watchdog.update(kStart + milliseconds(251));
  REQUIRE(changes.size() == 1);
  CHECK(changes[0].stale);
  CHECK(watchdog.stale(0));
}

TEST_CASE("each transition is reported once") {
  CommandWatchdog watchdog(milliseconds(250));
  watchdog.track(0);

  watchdog.received(0, kStart);
  CHECK(watchdog.update(kStart).size() == 1);
  CHECK(watchdog.update(kStart + milliseconds(1)).empty());

  CHECK(watchdog.update(kStart + milliseconds(300)).size() == 1);
  CHECK(watchdog.update(kStart + milliseconds(400)).empty());
}

TEST_CASE("steady commands keep a drone fresh") {
  CommandWatchdog watchdog(milliseconds(250));
  watchdog.track(0);

  for (int ms = 0; ms <= 2000; ms += 100) {
    watchdog.received(0, kStart + milliseconds(ms));
    watchdog.update(kStart + milliseconds(ms + 50));
    CHECK_FALSE(watchdog.stale(0));
  }
}

TEST_CASE("drones are watched independently") {
  CommandWatchdog watchdog(milliseconds(250));
  watchdog.track(0);
  watchdog.track(1);

  watchdog.received(1, kStart);
  const auto changes = watchdog.update(kStart);
  REQUIRE(changes.size() == 1);
  CHECK(changes[0].drone_id == 1);
  CHECK(watchdog.stale(0));
  CHECK_FALSE(watchdog.stale(1));
}

TEST_CASE("commands for an untracked drone are refused") {
  CommandWatchdog watchdog(milliseconds(250));
  watchdog.track(0);

  CHECK_FALSE(watchdog.received(7, kStart));
  CHECK(watchdog.stale(7));
  CHECK(watchdog.update(kStart).empty());
}
