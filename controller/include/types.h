#ifndef VOLASIM_NODE_TYPES_H
#define VOLASIM_NODE_TYPES_H

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <vector>

namespace vola {

struct state_t {
  Eigen::Vector3d pos  = Eigen::Vector3d::Zero();
  Eigen::Vector3d vel  = Eigen::Vector3d::Zero();
  Eigen::Vector3d acc  = Eigen::Vector3d::Zero();
  Eigen::Vector3d jerk = Eigen::Vector3d::Zero();
  Eigen::Matrix3d rot  = Eigen::Matrix3d::Identity();

  Eigen::Vector3d w        = Eigen::Vector3d::Zero();
  Eigen::Vector3d w_dot    = Eigen::Vector3d::Zero();
  double          yaw      = 0.;
  double          yaw_rate = 0.;
  double          time     = 0.;

  void reset() {
    pos  = Eigen::Vector3d::Zero();
    vel  = Eigen::Vector3d::Zero();
    acc  = Eigen::Vector3d::Zero();
    jerk = Eigen::Vector3d::Zero();
    rot  = Eigen::Matrix3d::Identity();

    w     = Eigen::Vector3d::Zero();
    w_dot = Eigen::Vector3d::Zero();

    time     = 0;
    yaw      = 0;
    yaw_rate = 0;
  }
};

struct trajectory_t {
  std::vector<state_t> states;

  // Between samples, interpolates. Holding the earlier sample turns the
  // reference into a staircase, and a controller ticking at about the sample
  // rate, with jitter, sees steps of zero, one or two samples: at a 10 ms
  // spacing that made a yaw turn's desired heading jump every tick.
  //
  // Past the end, hovers at the last point. The last sample's derivatives
  // describe motion still under way (a min-jerk trajectory ends with nonzero
  // jerk), and holding them asks the controller for a body rate forever.
  [[nodiscard]] state_t at_time(double t) const {
    if (states.empty()) {
      return {};
    }
    if (t <= states.front().time) {
      return states.front();
    }
    for (size_t i = 1; i < states.size(); ++i) {
      if (states[i].time > t) {
        return interpolate(states[i - 1], states[i], t);
      }
    }

    state_t hover  = states.back();
    hover.vel      = Eigen::Vector3d::Zero();
    hover.acc      = Eigen::Vector3d::Zero();
    hover.jerk     = Eigen::Vector3d::Zero();
    hover.w        = Eigen::Vector3d::Zero();
    hover.w_dot    = Eigen::Vector3d::Zero();
    hover.yaw_rate = 0.;
    return hover;
  }

 private:
  static state_t interpolate(const state_t& a, const state_t& b, double t) {
    const double span = b.time - a.time;
    if (!(span > 0.)) {
      return a;
    }
    const double u = std::clamp((t - a.time) / span, 0., 1.);

    state_t s;
    s.time     = t;
    s.pos      = a.pos + u * (b.pos - a.pos);
    s.vel      = a.vel + u * (b.vel - a.vel);
    s.acc      = a.acc + u * (b.acc - a.acc);
    s.jerk     = a.jerk + u * (b.jerk - a.jerk);
    s.w        = a.w + u * (b.w - a.w);
    s.w_dot    = a.w_dot + u * (b.w_dot - a.w_dot);
    s.yaw_rate = a.yaw_rate + u * (b.yaw_rate - a.yaw_rate);
    // The short way round, so samples either side of +-pi don't spin the
    // heading through a full turn.
    s.yaw = a.yaw + u * std::remainder(b.yaw - a.yaw, 2. * M_PI);
    s.rot = Eigen::Quaterniond(a.rot)
                .slerp(u, Eigen::Quaterniond(b.rot))
                .toRotationMatrix();
    return s;
  }
};

inline void compute_jerk(trajectory_t& traj) {
  if (traj.states.size() < 2) {
    return;
  }
  for (size_t i = 0; i < traj.states.size() - 1; ++i) {
    double dt = traj.states[i + 1].time - traj.states[i].time;
    if (dt > 0) {
      traj.states[i].jerk = (traj.states[i + 1].acc - traj.states[i].acc) / dt;
    }
  }
  traj.states.back().jerk = traj.states[traj.states.size() - 2].jerk;
}

}  // namespace vola

#endif
