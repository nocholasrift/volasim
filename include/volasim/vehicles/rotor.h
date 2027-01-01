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

  double thrust() const { return propeller.thrust(motor.speed()); }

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

// Each rotor's thrust for a collective thrust and body torque, giving up yaw
// first when the rotors can't produce it all. Yaw comes only from propeller
// drag, so a modest yaw demand can drive a pair of rotors to zero thrust;
// clipped on their own, the other pair's thrust goes unbalanced and the
// vehicle climbs and loses roll and pitch. So thrust, roll and pitch are
// allocated first, and the yaw share is scaled by the largest factor in
// [0, 1] that keeps every rotor within [0, max thrust].
inline Eigen::VectorXd allocateYawLast(const ThrustAllocation&   allocation,
                                       const std::vector<Rotor>& rotors,
                                       const Eigen::Vector4d& thrust_torque) {
  Eigen::Vector4d without_yaw = thrust_torque;
  without_yaw[3]              = 0.;
  const Eigen::VectorXd base  = allocation * without_yaw;
  const Eigen::VectorXd yaw   = allocation.col(3) * thrust_torque[3];

  double yaw_scale = 1.;
  for (Eigen::Index i = 0; i < base.size(); ++i) {
    const double max_thrust = rotors[static_cast<size_t>(i)].maxThrust();
    if (yaw[i] > 0.) {
      yaw_scale = std::min(yaw_scale, (max_thrust - base[i]) / yaw[i]);
    } else if (yaw[i] < 0.) {
      yaw_scale = std::min(yaw_scale, base[i] / -yaw[i]);
    }
  }
  return base + std::clamp(yaw_scale, 0., 1.) * yaw;
}

#endif
