#include <doctest.h>

#include <volasim/vehicles/rotor.h>

#include <vector>

namespace {

constexpr double kArm         = 0.17;
constexpr double kThrustCoeff = 8.54858e-6;
constexpr double kMomentCoeff = 0.016;
constexpr double kCollective  = 6.;
constexpr double kEachRotor   = kCollective / 4.;

enum RotorIndex { kFront, kLeft, kBack, kRight };

Rotor rotorAt(double x, double y, Spin spin) {
  return {Motor(838., 0.0125, 0.025), Propeller{kThrustCoeff, kMomentCoeff},
          Eigen::Vector3d(x, y, 0.), spin};
}

Eigen::VectorXd plusLayoutThrustsFor(double roll, double pitch, double yaw) {
  const std::vector<Rotor> rotors = {
      rotorAt(kArm, 0., Spin::kClockwise),
      rotorAt(0., kArm, Spin::kCounterClockwise),
      rotorAt(-kArm, 0., Spin::kClockwise),
      rotorAt(0., -kArm, Spin::kCounterClockwise),
  };

  return thrustAllocation(rotors) *
         Eigen::Vector4d(kCollective, roll, pitch, yaw);
}

}  // namespace

TEST_CASE("each torque axis shifts thrust between the rotors that produce it") {
  SUBCASE("roll moves thrust from the right rotor to the left") {
    constexpr double      kRoll  = 0.1;
    const double          shift  = kRoll / (2. * kArm);
    const Eigen::VectorXd thrust = plusLayoutThrustsFor(kRoll, 0., 0.);

    CHECK(thrust[kLeft] == doctest::Approx(kEachRotor + shift));
    CHECK(thrust[kRight] == doctest::Approx(kEachRotor - shift));
    CHECK(thrust[kFront] == doctest::Approx(kEachRotor));
    CHECK(thrust[kBack] == doctest::Approx(kEachRotor));
  }

  SUBCASE("pitch moves thrust from the front rotor to the back") {
    constexpr double      kPitch = 0.1;
    const double          shift  = kPitch / (2. * kArm);
    const Eigen::VectorXd thrust = plusLayoutThrustsFor(0., kPitch, 0.);

    CHECK(thrust[kBack] == doctest::Approx(kEachRotor + shift));
    CHECK(thrust[kFront] == doctest::Approx(kEachRotor - shift));
    CHECK(thrust[kLeft] == doctest::Approx(kEachRotor));
    CHECK(thrust[kRight] == doctest::Approx(kEachRotor));
  }

  SUBCASE(
      "yaw moves thrust from the counter-clockwise pair to the clockwise "
      "pair") {
    constexpr double      kYaw   = 0.01;
    const double          shift  = kYaw / (4. * kMomentCoeff);
    const Eigen::VectorXd thrust = plusLayoutThrustsFor(0., 0., kYaw);

    CHECK(thrust[kFront] == doctest::Approx(kEachRotor + shift));
    CHECK(thrust[kBack] == doctest::Approx(kEachRotor + shift));
    CHECK(thrust[kLeft] == doctest::Approx(kEachRotor - shift));
    CHECK(thrust[kRight] == doctest::Approx(kEachRotor - shift));
  }
}

TEST_CASE(
    "a propeller asked for negative thrust stops instead of producing NaN") {
  const Propeller propeller{kThrustCoeff, kMomentCoeff};

  CHECK(propeller.speedFor(-1.) == 0.);
}
