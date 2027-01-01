#ifndef VOLASIM_SIMULATION_COMMAND_WATCHDOG_H
#define VOLASIM_SIMULATION_COMMAND_WATCHDOG_H

#include <chrono>
#include <cstdint>
#include <map>
#include <optional>
#include <vector>

// Tracks when each drone last got a command, so the sim can cut a drone's
// motors once its controller goes quiet. A drone stays in the air only while
// something is actively flying it: a dead controller should drop the drone,
// not leave it holding its last command and drifting off.
//
// Takes the time from the caller rather than reading a clock, like LoopPacer,
// so a test can drive it. Not thread-safe; the caller locks.
class CommandWatchdog {
 public:
  using Clock = std::chrono::steady_clock;

  explicit CommandWatchdog(Clock::duration timeout) : timeout_(timeout) {}

  // Starts watching a drone. It begins stale: until a command arrives there is
  // nothing to fly it with.
  void track(std::uint32_t drone_id) { drones_.try_emplace(drone_id); }

  // Records a command for the drone. Returns false for a drone that isn't
  // tracked, whose command the caller should drop.
  bool received(std::uint32_t drone_id, Clock::time_point when) {
    const auto it = drones_.find(drone_id);
    if (it == drones_.end()) {
      return false;
    }
    it->second.last_command = when;
    return true;
  }

  struct Change {
    std::uint32_t drone_id;
    bool          stale;  // true: it just went stale; false: it just recovered
  };

  // Checks every drone against `now` and returns the ones whose state flipped
  // since the last call, so each transition is reported once.
  std::vector<Change> update(Clock::time_point now) {
    std::vector<Change> changes;
    for (auto& [drone_id, drone] : drones_) {
      const bool stale =
          !drone.last_command || now - *drone.last_command > timeout_;
      if (stale != drone.stale) {
        drone.stale = stale;
        changes.push_back({drone_id, stale});
      }
    }
    return changes;
  }

  // As of the last update().
  [[nodiscard]] bool stale(std::uint32_t drone_id) const {
    const auto it = drones_.find(drone_id);
    return it == drones_.end() || it->second.stale;
  }

  [[nodiscard]] bool everCommanded(std::uint32_t drone_id) const {
    const auto it = drones_.find(drone_id);
    return it != drones_.end() && it->second.last_command.has_value();
  }

  [[nodiscard]] Clock::duration timeout() const { return timeout_; }

 private:
  struct Drone {
    std::optional<Clock::time_point> last_command;
    bool                             stale{true};
  };

  Clock::duration                timeout_;
  std::map<std::uint32_t, Drone> drones_;
};

#endif
