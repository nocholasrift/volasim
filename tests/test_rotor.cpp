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

namespace {

std::vector<Rotor> plusLayout() {
  return {
      rotorAt(kArm, 0., Spin::kClockwise),
      rotorAt(0., kArm, Spin::kCounterClockwise),
      rotorAt(-kArm, 0., Spin::kClockwise),
      rotorAt(0., -kArm, Spin::kCounterClockwise),
  };
}

// The thrust and body torque a set of rotor thrusts actually produces.
Eigen::Vector4d wrenchOf(const std::vector<Rotor>& rotors,
                         const Eigen::VectorXd&    thrusts) {
  Eigen::Vector4d wrench = Eigen::Vector4d::Zero();
  for (size_t i = 0; i < rotors.size(); ++i) {
    const double thrust  = thrusts[static_cast<Eigen::Index>(i)];
    wrench[0]           += thrust;
    wrench.tail<3>()    += rotors[i].torque(thrust);
  }
  return wrench;
}

}  // namespace

TEST_CASE("a yaw demand the rotors can meet is allocated in full") {
  const std::vector<Rotor> rotors = plusLayout();
  const Eigen::Vector4d    demand(kCollective, 0.01, -0.02, 0.03);

  const Eigen::VectorXd thrusts =
      allocateYawLast(thrustAllocation(rotors), rotors, demand);
  CHECK(wrenchOf(rotors, thrusts).isApprox(demand, 1e-9));
}

TEST_CASE("too much yaw gives way, keeping thrust, roll and pitch") {
  // 0.5 N m of yaw is several times what hover thrust can make from drag:
  // allocated in full it would ask for negative thrust from one pair.
  const std::vector<Rotor> rotors = plusLayout();
  const Eigen::Vector4d    demand(kCollective, 0.05, -0.04, 0.5);

  const Eigen::VectorXd thrusts =
      allocateYawLast(thrustAllocation(rotors), rotors, demand);
  for (size_t i = 0; i < rotors.size(); ++i) {
    const double thrust = thrusts[static_cast<Eigen::Index>(i)];
    CHECK(thrust >= -1e-12);
    CHECK(thrust <= rotors[i].maxThrust() + 1e-12);
  }

  const Eigen::Vector4d achieved = wrenchOf(rotors, thrusts);
  CHECK(achieved[0] == doctest::Approx(kCollective));
  CHECK(achieved[1] == doctest::Approx(0.05));
  CHECK(achieved[2] == doctest::Approx(-0.04));
  // As much yaw as fits, the way it was asked for.
  CHECK(achieved[3] > 0.);
  CHECK(achieved[3] < 0.5);
  CHECK(thrusts.minCoeff() == doctest::Approx(0.).epsilon(1e-9));
}
