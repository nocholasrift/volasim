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

  void setCommand(double speed) {
    command_ = std::clamp(speed, 0., max_speed_);
  }

  void step(double dt) {
    if (dt != decay_dt_) {
      decay_up_   = std::exp(-dt / time_constant_up_);
      decay_down_ = std::exp(-dt / time_constant_down_);
      decay_dt_   = dt;
    }

    const double decay = command_ > speed_ ? decay_up_ : decay_down_;
    speed_             = command_ + (speed_ - command_) * decay;
  }

  double command() const { return command_; }
  double speed() const { return speed_; }
  double maxSpeed() const { return max_speed_; }

 private:
  double max_speed_;
  double time_constant_up_;
  double time_constant_down_;

  double command_{0.};
  double speed_{0.};

  double decay_dt_{0.};
  double decay_up_{1.};
  double decay_down_{1.};
};

#endif
