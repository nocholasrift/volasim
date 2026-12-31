#ifndef VOLASIM_SIMULATION_GOAL_BOARD_H
#define VOLASIM_SIMULATION_GOAL_BOARD_H

#include <chrono>
#include <cmath>
#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <vector>

// World frame: metres, and yaw in radians.
struct GoalPose {
  float x{0.F};
  float y{0.F};
  float z{0.F};
  float yaw{0.F};
};

// A NaN or infinite goal would reach the controller as a NaN thrust, so it is
// refused before it can become the current goal.
inline bool isFinite(const GoalPose& pose) {
  return std::isfinite(pose.x) && std::isfinite(pose.y) &&
         std::isfinite(pose.z) && std::isfinite(pose.yaw);
}

struct DroneGoal {
  std::uint32_t drone_id{0};
  GoalPose      pose;
  std::uint64_t seq{0};
};

// The sim's current goal per drone, and the one place a goal's seq is assigned.
// The GUI and goal requests from the cmd socket both write here, so they can
// never disagree about the current goal; the comms thread publishes from here.
// Safe to call from any thread.
class GoalBoard {
 public:
  // Each drone's first goal gets first_seq. 0 is taken to mean 1, since a seq
  // of 0 marks a drone with no goal yet.
  explicit GoalBoard(std::uint64_t first_seq = 1)
      : first_seq_(first_seq == 0 ? 1 : first_seq) {}

  // A first_seq past any a previous run of the sim handed out, so a node that
  // outlives a sim restart can't mistake the new run's first goal for one it
  // has already acted on: microseconds since the epoch.
  static std::uint64_t firstSeqFromClock() {
    return static_cast<std::uint64_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::system_clock::now().time_since_epoch())
            .count());
  }

  // Sets the drone's goal and returns the seq it was given: first_seq for the
  // drone's first goal, then one more than its previous goal.
  std::uint64_t set(std::uint32_t drone_id, const GoalPose& pose) {
    std::lock_guard<std::mutex> lock(mtx_);

    DroneGoal& goal = goals_[drone_id];
    goal.drone_id   = drone_id;
    goal.pose       = pose;
    goal.seq        = goal.seq == 0 ? first_seq_ : goal.seq + 1;

    changed_.insert(drone_id);
    return goal.seq;
  }

  [[nodiscard]] std::optional<DroneGoal> current(std::uint32_t drone_id) const {
    std::lock_guard<std::mutex> lock(mtx_);

    const auto it = goals_.find(drone_id);
    if (it == goals_.end()) {
      return std::nullopt;
    }
    return it->second;
  }

  // The goals set since the last call: only the newest per drone, since an
  // overwritten goal was never current long enough to matter.
  std::vector<DroneGoal> takeChanged() {
    std::lock_guard<std::mutex> lock(mtx_);

    std::vector<DroneGoal> changed;
    changed.reserve(changed_.size());
    for (const std::uint32_t drone_id : changed_) {
      changed.push_back(goals_.at(drone_id));
    }
    changed_.clear();
    return changed;
  }

  // Every drone's current goal, ordered by drone id.
  [[nodiscard]] std::vector<DroneGoal> all() const {
    std::lock_guard<std::mutex> lock(mtx_);

    std::vector<DroneGoal> goals;
    goals.reserve(goals_.size());
    for (const auto& [drone_id, goal] : goals_) {
      goals.push_back(goal);
    }
    return goals;
  }

 private:
  std::uint64_t                      first_seq_;
  mutable std::mutex                 mtx_;
  std::map<std::uint32_t, DroneGoal> goals_;
  std::set<std::uint32_t>            changed_;
};

#endif
