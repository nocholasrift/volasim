#ifndef ROTOR_H
#define ROTOR_H

#include <volasim/vehicles/motor.h>
#include <volasim/vehicles/propeller.h>

#include <Eigen/Dense>

#include <algorithm>
#include <stdexcept>
#include <vector>

enum class Spin { kClockwise, kCounterClockwise };

struct Rotor {
  Motor           motor;
  Propeller       propeller;
  Eigen::Vector3d position;
  Spin            spin;

  // Now, from the motor's speed.
  double thrust() const { return propeller.thrust(motor.speed()); }
  // Averaged over the last step: what the physics step applies.
  double thrustOverStep() const {
    return propeller.thrust_coeff * motor.meanSquareSpeed();
  }

  double maxThrust() const { return propeller.thrust(motor.maxSpeed()); }

  Eigen::Vector3d torque(double thrust) const {
    const Eigen::Vector3d spin_axis(0., 0.,
                                    spin == Spin::kCounterClockwise ? 1. : -1.);

    return position.cross(thrust * Eigen::Vector3d::UnitZ()) -
           propeller.dragTorque(thrust) * spin_axis;
  }
};

using ThrustAllocation = Eigen::Matrix<double, Eigen::Dynamic, 4>;

inline ThrustAllocation thrustAllocation(const std::vector<Rotor>& rotors) {
  Eigen::Matrix<double, 4, Eigen::Dynamic> effect(4, rotors.size());
  for (size_t i = 0; i < rotors.size(); ++i) {
    effect(0, i)             = 1.;
    effect.block<3, 1>(1, i) = rotors[i].torque(1.);
  }

  const Eigen::CompleteOrthogonalDecomposition<
      Eigen::Matrix<double, 4, Eigen::Dynamic>>
      decomposition(effect);

  if (decomposition.rank() < 4) {
    throw std::invalid_argument(
        "[Rotor] layout cannot produce thrust and torque about every axis");
  }

  return decomposition.pseudoInverse();
}

// The largest k in [0, 1] keeping every rotor's base + k * share within
// [0, max thrust]; 0 when base is already outside it.
inline double largestFit(const Eigen::VectorXd&    base,
                         const Eigen::VectorXd&    share,
                         const std::vector<Rotor>& rotors) {
  double k = 1.;
  for (Eigen::Index i = 0; i < base.size(); ++i) {
    const double max_thrust = rotors[static_cast<size_t>(i)].maxThrust();
    if (share[i] > 0.) {
      k = std::min(k, (max_thrust - base[i]) / share[i]);
    } else if (share[i] < 0.) {
      k = std::min(k, base[i] / -share[i]);
    }
  }
  return std::clamp(k, 0., 1.);
}

// Each rotor's thrust for a collective thrust and body torque, giving up what
// matters least when the rotors can't produce it all: collective thrust
// first, then roll and pitch, then yaw. Clipping each rotor on its own instead
// leaves the others' thrust unbalanced, so the vehicle climbs and the torque
// it gets can point the wrong way. Yaw comes only from propeller drag, so a
// modest yaw demand is what usually saturates.
//
// Roll and pitch are scaled together, so the torque keeps its direction, by
// the largest factor in [0, 1] that fits alongside the thrust; yaw then by the
// largest that fits in what is left. A thrust the rotors can't make at all
// gets neither.
//
// The cost of keeping thrust first: near zero or full collective there is
// little room for torque, and at zero there is none, so a vehicle tipped past
// 90 degrees (its controller then asks for no upward thrust) can't right
// itself. Autopilots that prioritise attitude instead shift the collective to
// make room for roll and pitch (PX4 and Betaflight "airmode").
inline Eigen::VectorXd allocateByPriority(
    const ThrustAllocation& allocation, const std::vector<Rotor>& rotors,
    const Eigen::Vector4d& thrust_torque) {
  const Eigen::VectorXd lift = allocation.col(0) * thrust_torque[0];
  const Eigen::VectorXd tilt = allocation.col(1) * thrust_torque[1] +
                               allocation.col(2) * thrust_torque[2];
  const Eigen::VectorXd yaw = allocation.col(3) * thrust_torque[3];

  const Eigen::VectorXd tilted = lift + largestFit(lift, tilt, rotors) * tilt;
  return tilted + largestFit(tilted, yaw, rotors) * yaw;
}

#endif
