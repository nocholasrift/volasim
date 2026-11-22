#ifndef ROTOR_H
#define ROTOR_H

#include <volasim/vehicles/motor.h>
#include <volasim/vehicles/propeller.h>

#include <Eigen/Dense>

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

#endif
