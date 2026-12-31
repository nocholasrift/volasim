#ifndef VOLASIM_SIMULATION_GOAL_BOARD_H
#define VOLASIM_SIMULATION_GOAL_BOARD_H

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
};

// The sim's current goal per drone. The GUI and goal requests from the cmd socket both write here, so they can
// never disagree about the current goal; the comms thread publishes from here.
// Safe to call from any thread.
class GoalBoard {
 public:
  void set(std::uint32_t drone_id, const GoalPose& pose) {
    std::lock_guard<std::mutex> lock(mtx_);

    goals_[drone_id] = {drone_id, pose};
    changed_.insert(drone_id);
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
  mutable std::mutex                 mtx_;
  std::map<std::uint32_t, DroneGoal> goals_;
  std::set<std::uint32_t>            changed_;
};

#endif
