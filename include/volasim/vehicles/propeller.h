#ifndef PROPELLER_H
#define PROPELLER_H

#include <algorithm>
#include <cmath>

struct Propeller {
  double thrust_coeff;
  double moment_coeff;

  double thrust(double speed) const { return thrust_coeff * speed * speed; }

  double dragTorque(double thrust) const { return moment_coeff * thrust; }

  double speedFor(double thrust) const {
    return std::sqrt(std::max(thrust, 0.) / thrust_coeff);
  }
};

#endif
