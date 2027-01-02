#ifndef VOLASIM_CONTROLLER_MINSNAP_GENERATOR_H
#define VOLASIM_CONTROLLER_MINSNAP_GENERATOR_H

#include <types.h>

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstddef>

// A rest-to-rest minimum-snap trajectory: velocity, acceleration and jerk are
// zero at both ends. A quadrotor's attitude follows acceleration and its body
// rate follows jerk (differential flatness), so it arrives level and no longer
// rotating. A min-jerk trajectory ends with jerk still nonzero, which asks the
// drone to stop rotating instantly at the goal.
//
// The profile is the unique degree-7 polynomial meeting those conditions:
// s(tau) = 35 tau^4 - 84 tau^5 + 70 tau^6 - 20 tau^7, tau = t / duration.
class MinSnapGenerator {
 public:
  // Peak speed is this times distance / duration, reached halfway.
  static constexpr double kPeakSpeedFactor = 35. / 16.;

  // Peak acceleration is this times distance / duration^2, reached where jerk
  // crosses zero: tau = (5 -+ sqrt 5) / 10. About 7.51.
  static double peakAccelFactor() { return s2At(0.1 * (5. - std::sqrt(5.))); }

  // The shortest duration for a move of this length whose peak speed and
  // acceleration stay within the limits. Long moves are set by speed, short
  // ones by acceleration, which is the drone's tilt.
  static double durationFor(double distance, double max_speed,
                            double max_accel) {
    return std::max(kPeakSpeedFactor * distance / max_speed,
                    std::sqrt(peakAccelFactor() * distance / max_accel));
  }

  [[nodiscard]] vola::trajectory_t get_trajectory(
      const Eigen::Vector3d& curr_pos, const Eigen::Vector3d& target_pos,
      double duration, double step_size = 1e-2) const {
    vola::trajectory_t traj;
    if (!(duration > 0.) || !(step_size > 0.)) {
      return traj;
    }

    const Eigen::Vector3d move = target_pos - curr_pos;
    const auto            intervals =
        static_cast<std::size_t>(std::ceil(duration / step_size));
    traj.states.reserve(intervals + 1);

    for (std::size_t step = 0; step <= intervals; ++step) {
      const double t =
          std::min(static_cast<double>(step) * step_size, duration);
      const double tau = t / duration;
      const double t2  = tau * tau;
      const double t3  = t2 * tau;
      const double t4  = t3 * tau;
      const double t5  = t4 * tau;
      const double t6  = t5 * tau;
      const double t7  = t6 * tau;

      const double s  = 35. * t4 - 84. * t5 + 70. * t6 - 20. * t7;
      const double s1 = 140. * t3 - 420. * t4 + 420. * t5 - 140. * t6;
      const double s2 = s2At(tau);
      const double s3 = 840. * tau - 5040. * t2 + 8400. * t3 - 4200. * t4;

      vola::state_t& state = traj.states.emplace_back();
      state.time           = t;
      state.pos            = curr_pos + move * s;
      state.vel            = move * (s1 / duration);
      state.acc            = move * (s2 / (duration * duration));
      state.jerk           = move * (s3 / (duration * duration * duration));
    }
    return traj;
  }

 private:
  // The profile's second derivative in tau.
  static double s2At(double tau) {
    const double t2 = tau * tau;
    const double t3 = t2 * tau;
    return 420. * t2 - 1680. * t3 + 2100. * t3 * tau - 840. * t3 * t2;
  }
};

#endif
