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

namespace {

// The "+" layout's effect matrix, derived by hand rather than from
// Rotor::torque: row 0 is thrust; roll is y * T and pitch is -x * T (r x T z);
// yaw is the drag reaction, +c T for a clockwise rotor and -c T for a
// counter-clockwise one.
Eigen::Matrix4d plusLayoutEffect() {
  const double    a = kArm;
  const double    c = kMomentCoeff;
  Eigen::Matrix4d effect;
  //        front   left    back    right
  effect << 1., 1., 1., 1.,  //
      0., a, 0., -a,         //
      -a, 0., a, 0.,         //
      c, -c, c, -c;
  return effect;
}

}  // namespace

TEST_CASE(
    "yaw-last allocation is the allocation matrix with yaw scaled to fit") {
  const std::vector<Rotor> rotors     = plusLayout();
  const ThrustAllocation   allocation = thrustAllocation(rotors);
  const Eigen::Matrix4d    effect     = plusLayoutEffect();
  const double             max_thrust = rotors.front().maxThrust();

  // The hand-derived effect matrix is what the allocation inverts.
  REQUIRE((effect * allocation).isApprox(Eigen::Matrix4d::Identity(), 1e-9));

  // Each way the allocation can come out, so the sweep is known to cover them.
  int full_yaw = 0, pinned_at_zero = 0, pinned_at_max = 0, out_of_reach = 0;

  for (const double collective : {2., kCollective, 18., 23., 25.}) {
    for (const double yaw : {-0.5, -0.12, -0.02, 0.02, 0.12, 0.5}) {
      const Eigen::Vector4d demand(collective, 0.03, -0.02, yaw);
      const Eigen::VectorXd thrusts =
          allocateYawLast(allocation, rotors, demand);
      CAPTURE(collective);
      CAPTURE(yaw);

      // Thrust, roll and pitch exactly as asked; yaw a fraction k of it.
      const Eigen::Vector4d produced = effect * thrusts;
      CHECK(produced.head<3>().isApprox(demand.head<3>(), 1e-9));
      const double k = produced[3] / yaw;
      CHECK(k >= -1e-12);
      CHECK(k <= 1. + 1e-12);

      // Literally A (T, roll, pitch, 0) + k A (0, 0, 0, yaw).
      Eigen::Vector4d without_yaw     = demand;
      without_yaw[3]                  = 0.;
      const Eigen::VectorXd base      = allocation * without_yaw;
      const Eigen::VectorXd yaw_share = allocation.col(3) * yaw;
      CHECK((thrusts - (base + k * yaw_share)).norm() < 1e-9);

      const bool base_fits =
          base.minCoeff() >= 0. && base.maxCoeff() <= max_thrust;
      if (!base_fits) {
        // Nothing to give: the demand is out of reach before any yaw.
        CHECK(k == doctest::Approx(0.));
        ++out_of_reach;
        continue;
      }

      // Within every rotor's range...
      CHECK(thrusts.minCoeff() >= -1e-9);
      CHECK(thrusts.maxCoeff() <= max_thrust + 1e-9);
      // ...and the most yaw that is: all of it, or a rotor pinned at a limit
      // that any more yaw would push past.
      if (k < 1. - 1e-9) {
        const Eigen::VectorXd more = base + (k + 1e-6) * yaw_share;
        CHECK((more.minCoeff() < 0. || more.maxCoeff() > max_thrust));
        ++(more.minCoeff() < 0. ? pinned_at_zero : pinned_at_max);
      } else {
        ++full_yaw;
      }
    }
  }

  CHECK(full_yaw > 0);
  CHECK(pinned_at_zero > 0);
  CHECK(pinned_at_max > 0);
  CHECK(out_of_reach > 0);
}
