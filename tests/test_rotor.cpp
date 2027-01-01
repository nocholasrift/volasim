#include <doctest.h>

#include <volasim/vehicles/rotor.h>

#include <stdexcept>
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
      allocateByPriority(thrustAllocation(rotors), rotors, demand);
  CHECK(wrenchOf(rotors, thrusts).isApprox(demand, 1e-9));
}

TEST_CASE("too much yaw gives way, keeping thrust, roll and pitch") {
  // 0.5 N m of yaw is several times what hover thrust can make from drag:
  // allocated in full it would ask for negative thrust from one pair.
  const std::vector<Rotor> rotors = plusLayout();
  const Eigen::Vector4d    demand(kCollective, 0.05, -0.04, 0.5);

  const Eigen::VectorXd thrusts =
      allocateByPriority(thrustAllocation(rotors), rotors, demand);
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

TEST_CASE("priority allocation is the allocation matrix, scaled to fit") {
  const std::vector<Rotor> rotors     = plusLayout();
  const ThrustAllocation   allocation = thrustAllocation(rotors);
  const Eigen::Matrix4d    effect     = plusLayoutEffect();
  const double             max_thrust = rotors.front().maxThrust();

  // The hand-derived effect matrix is what the allocation inverts.
  REQUIRE((effect * allocation).isApprox(Eigen::Matrix4d::Identity(), 1e-9));

  const auto fits = [max_thrust](const Eigen::VectorXd& thrusts) {
    return thrusts.minCoeff() >= -1e-9 &&
           thrusts.maxCoeff() <= max_thrust + 1e-9;
  };

  // Each way an allocation can come out, so the sweep is known to cover them.
  int all_of_it = 0, yaw_scaled = 0, tilt_scaled = 0, lift_out_of_reach = 0;

  for (const double collective : {2., kCollective, 18., 23., 25.}) {
    for (const Eigen::Vector2d roll_pitch :
         {Eigen::Vector2d(0.03, -0.02), Eigen::Vector2d(0.8, 0.3),
          Eigen::Vector2d(3., 0.)}) {
      for (const double yaw : {-0.5, -0.12, -0.02, 0.02, 0.12, 0.5}) {
        const Eigen::Vector4d demand(collective, roll_pitch.x(), roll_pitch.y(),
                                     yaw);
        const Eigen::VectorXd thrusts =
            allocateByPriority(allocation, rotors, demand);
        CAPTURE(collective);
        CAPTURE(roll_pitch.transpose());
        CAPTURE(yaw);

        const Eigen::VectorXd lift = allocation.col(0) * collective;
        const Eigen::VectorXd tilt = allocation.col(1) * roll_pitch.x() +
                                     allocation.col(2) * roll_pitch.y();
        const Eigen::VectorXd yaw_share = allocation.col(3) * yaw;

        if (!fits(lift)) {
          // A thrust the rotors can't make: no torque is added to it.
          CHECK((thrusts - lift).norm() < 1e-9);
          ++lift_out_of_reach;
          continue;
        }

        // Thrust exactly; roll and pitch one fraction of what was asked, so
        // the torque keeps its direction; yaw another.
        const Eigen::Vector4d produced = effect * thrusts;
        CHECK(produced[0] == doctest::Approx(collective));
        const double k_tilt = produced[1] / roll_pitch.x();
        CHECK(produced[2] == doctest::Approx(k_tilt * roll_pitch.y()));
        const double k_yaw = produced[3] / yaw;
        CHECK(k_tilt >= -1e-12);
        CHECK(k_tilt <= 1. + 1e-12);
        CHECK(k_yaw >= -1e-12);
        CHECK(k_yaw <= 1. + 1e-12);
        CHECK((thrusts - (lift + k_tilt * tilt + k_yaw * yaw_share)).norm() <
              1e-9);
        CHECK(fits(thrusts));

        // Each the most that fits: all of it, or any more pushes a rotor out
        // of range. Yaw can still fit beside a roll/pitch pinned at a limit,
        // if it moves the pinned rotor away from it.
        const Eigen::VectorXd tilted = lift + k_tilt * tilt;
        if (k_tilt < 1. - 1e-9) {
          CHECK_FALSE(fits(lift + (k_tilt + 1e-6) * tilt));
        }
        if (k_yaw < 1. - 1e-9) {
          CHECK_FALSE(fits(tilted + (k_yaw + 1e-6) * yaw_share));
        }
        if (k_tilt < 1. - 1e-9) {
          ++tilt_scaled;
        } else if (k_yaw < 1. - 1e-9) {
          ++yaw_scaled;
        } else {
          ++all_of_it;
        }
      }
    }
  }

  CHECK(all_of_it > 0);
  CHECK(yaw_scaled > 0);
  CHECK(tilt_scaled > 0);
  CHECK(lift_out_of_reach > 0);
}

TEST_CASE("too much roll gives way instead of climbing or reversing yaw") {
  // The case clipping each rotor got wrong: at hover, 3 N m of roll asks one
  // rotor for negative thrust. Clipped, collective rose 40% and yaw reversed.
  const std::vector<Rotor> rotors = plusLayout();
  const Eigen::Vector4d    demand(6.67, 3., 0., 0.05);

  const Eigen::VectorXd thrusts =
      allocateByPriority(thrustAllocation(rotors), rotors, demand);
  const Eigen::Vector4d produced = plusLayoutEffect() * thrusts;
  CHECK(produced[0] == doctest::Approx(6.67));
  CHECK(produced[1] > 0.);
  CHECK(produced[1] < 3.);
  CHECK(produced[2] == doctest::Approx(0.).epsilon(1e-9));
  CHECK(produced[3] >= -1e-12);
}

TEST_CASE("a rotor's thrust comes from its speed, not its command") {
  Rotor rotor = rotorAt(kArm, 0., Spin::kClockwise);
  rotor.motor.setCommand(500.);
  // Commanded but not yet spun up: no thrust.
  CHECK(rotor.thrust() == doctest::Approx(0.));
  CHECK(rotor.thrustOverStep() == doctest::Approx(0.));

  rotor.motor.step(0.005);
  const double speed = rotor.motor.speed();
  CHECK(speed > 0.);
  CHECK(speed < 500.);
  CHECK(rotor.thrust() == doctest::Approx(kThrustCoeff * speed * speed));
  // Averaged over the step it was still spinning up through: less than now.
  CHECK(rotor.thrustOverStep() > 0.);
  CHECK(rotor.thrustOverStep() < rotor.thrust());
}

TEST_CASE("a layout that can't torque about every axis is refused") {
  // All four on the x axis: nothing to roll with.
  const std::vector<Rotor> inline_rotors = {
      rotorAt(0.3, 0., Spin::kClockwise),
      rotorAt(0.1, 0., Spin::kCounterClockwise),
      rotorAt(-0.1, 0., Spin::kClockwise),
      rotorAt(-0.3, 0., Spin::kCounterClockwise),
  };
  CHECK_THROWS_AS(thrustAllocation(inline_rotors), std::invalid_argument);
}
