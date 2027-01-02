#ifndef MOTOR_H
#define MOTOR_H

#include <algorithm>
#include <cmath>

class Motor {
 public:
  Motor(double max_speed, double time_constant_up, double time_constant_down)
      : max_speed_(max_speed),
        time_constant_up_(time_constant_up),
        time_constant_down_(time_constant_down) {}

  // A command that isn't a number stops the motor: std::clamp passes NaN
  // through, and the speed would stay NaN from then on.
  void setCommand(double speed) {
    command_ = std::isfinite(speed) ? std::clamp(speed, 0., max_speed_) : 0.;
  }

  void step(double dt) {
    if (!(dt > 0.)) {
      return;
    }
    if (dt != decay_dt_) {
      // expm1 keeps 1 - e^(-x) accurate for a step much shorter than tau,
      // where 1 - exp(-x) loses it all to cancellation.
      closed_up_      = -std::expm1(-dt / time_constant_up_);
      closed_down_    = -std::expm1(-dt / time_constant_down_);
      closed_up_sq_   = -std::expm1(-2. * dt / time_constant_up_);
      closed_down_sq_ = -std::expm1(-2. * dt / time_constant_down_);
      decay_dt_       = dt;
    }

    // The fraction of the gap to the command that closes over the step, and
    // the same for its square.
    const bool   spinning_up = command_ > speed_;
    const double closed      = spinning_up ? closed_up_ : closed_down_;
    const double closed_sq   = spinning_up ? closed_up_sq_ : closed_down_sq_;
    const double time_constant =
        spinning_up ? time_constant_up_ : time_constant_down_;

    // Over the step the speed is command + gap e^(-t/tau). Its integral is
    // the angle turned, and the mean of its square is what thrust, which goes
    // with speed squared, averages over the step: both exact at any step
    // size, where the speed at the step's end would drop the lag whenever the
    // step is longer than tau.
    const double gap  = speed_ - command_;
    angle_           += command_ * dt + gap * time_constant * closed;
    angle_            = std::fmod(angle_, 2. * M_PI);
    // A mean square can't be negative; what rounding leaves is clamped off.
    mean_square_speed_ =
        std::max(0., command_ * command_ +
                         (2. * command_ * gap * time_constant * closed +
                          gap * gap * 0.5 * time_constant * closed_sq) /
                             dt);
    speed_ = command_ + gap * (1. - closed);
  }

  double command() const { return command_; }
  double speed() const { return speed_; }
  // Radians turned, in [0, 2 pi): only for drawing the propeller.
  double angle() const { return angle_; }
  // Mean of speed squared over the last step.
  double meanSquareSpeed() const { return mean_square_speed_; }
  double maxSpeed() const { return max_speed_; }

 private:
  double max_speed_;
  double time_constant_up_;
  double time_constant_down_;

  double command_{0.};
  double speed_{0.};
  double angle_{0.};
  double mean_square_speed_{0.};

  double decay_dt_{0.};
  double closed_up_{0.};
  double closed_down_{0.};
  double closed_up_sq_{0.};
  double closed_down_sq_{0.};
};

#endif
