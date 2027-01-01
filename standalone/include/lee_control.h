#ifndef STANDALONE_LEE_CONTROL_H
#define STANDALONE_LEE_CONTROL_H

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>

#include <blackbox/blackbox.h>
#include <Eigen/Core>
#include <zmq.hpp>

#include "lee_controller.h"
#include "types.h"

// Flies one drone along whatever trajectory a planner sends it. It binds its
// own trajectory input (Socket::kControl), so any planner can connect to it and
// swapping planners needs no change here. It never reads goals: that's the
// planner's job.
class LeeControl {
 public:
  // Gains in `overrides` replace the defaults, by name ("kR_yaw", ...).
  explicit LeeControl(
      std::uint32_t                                       drone_id,
      const std::unordered_map<std::string_view, double>& overrides  = {},
      double                                              control_dt = 0.01);
  ~LeeControl();

  LeeControl(LeeControl&)                   = delete;
  LeeControl(LeeControl&&)                  = delete;
  LeeControl& operator=(LeeControl& other)  = delete;
  LeeControl& operator=(LeeControl&& other) = delete;

  void run();
  void stop();

  void requestStop() { running_ = false; }

 private:
  struct tick_t {
    double            traj_t   = 0.;
    double            traj_end = 0.;
    uint64_t          traj_seq = 0;
    double            lag_s    = 0.;
    int64_t           stamp_ns = 0;
    vola::state_t     desired;
    vola::state_t     local;
    Eigen::Vector4d   cmd = Eigen::Vector4d::Zero();  // thrust, torque xyz
    vola::lee_debug_t dbg;
  };

  void receiveLoop();
  void handleState(const zmq::message_t& payload);
  void controlLoop();
  void pollTrajectory();
  void sendIdle();
  void drawTrajectory(const vola::trajectory_t& traj);
  void recordTick(const tick_t& tick);
  void logEvents(const tick_t& tick);

  std::uint32_t drone_id_;
  std::string   frame_;  // the drone's odom frame, for debug scenes

  zmq::context_t      ctx_;
  zmq::socket_t       state_sub_;  // from the sim
  blackbox::Publisher cmd_pub_;    // to the sim
  zmq::socket_t       traj_sub_;   // bound; planners connect

  vola::state_t state_;
  std::mutex    state_mtx_;

  std::atomic_bool initialized_{false};
  std::atomic_bool traj_set_{false};
  std::atomic_bool running_{false};

  vola::LeeController controller_;
  vola::trajectory_t  active_traj_;
  uint64_t            traj_seq_ = 0;  // guarded by traj_mtx_
  std::mutex          traj_mtx_;

  // Control thread only.
  tick_t prev_tick_;
  bool   has_prev_tick_ = false;

  std::chrono::steady_clock::time_point traj_start_;
  std::chrono::steady_clock::time_point last_tick_;
  double                                control_dt_;

  std::unordered_map<std::string_view, double> params_;

  std::thread recv_thread_;
  std::thread traj_thread_;
};

#endif
