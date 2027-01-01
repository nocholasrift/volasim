#include <doctest.h>

#include <volasim/vehicles/motor.h>

#include <cmath>

namespace {

constexpr double kMaxSpeed         = 838.;
constexpr double kTimeConstantUp   = 0.0125;
constexpr double kTimeConstantDown = 0.025;

double speedAfter(Motor& motor, double seconds, double dt) {
  const long steps = std::lround(seconds / dt);
  for (long i = 0; i < steps; ++i) {
    motor.step(dt);
  }
  return motor.speed();
}

}  // namespace

TEST_CASE(
    "spin-up and spin-down follow their own time constants at any step size") {
  constexpr double kCommand                          = 500.;
  const double     remaining_after_one_time_constant = std::exp(-1.);

  for (const double dt : {1e-4, 2.5e-3}) {
    CAPTURE(dt);
    Motor motor(kMaxSpeed, kTimeConstantUp, kTimeConstantDown);

    motor.setCommand(kCommand);
    CHECK(speedAfter(motor, kTimeConstantUp, dt) ==
          doctest::Approx(kCommand * (1. - remaining_after_one_time_constant)));
    REQUIRE(speedAfter(motor, 1., dt) == doctest::Approx(kCommand));

    motor.setCommand(0.);
    CHECK(speedAfter(motor, kTimeConstantDown, dt) ==
          doctest::Approx(kCommand * remaining_after_one_time_constant));
  }
}

TEST_CASE("a command beyond max speed settles at max speed") {
  Motor motor(kMaxSpeed, kTimeConstantUp, kTimeConstantDown);

  motor.setCommand(2. * kMaxSpeed);

  CHECK(speedAfter(motor, 1., 1e-3) == doctest::Approx(kMaxSpeed));
}

TEST_CASE("a motor reports the command it is following, after clamping") {
  Motor motor(800., 0.0125, 0.025);

  motor.setCommand(500.);
  CHECK(motor.command() == doctest::Approx(500.));

  // What the motor is actually chasing: telemetry shows saturation as a
  // command pinned at 0 or max speed.
  motor.setCommand(2000.);
  CHECK(motor.command() == doctest::Approx(800.));
  motor.setCommand(-10.);
  CHECK(motor.command() == doctest::Approx(0.));
}

TEST_CASE("a propeller's angle is the exact integral of its speed") {
  // Spin-up from rest toward c: speed c (1 - e^(-t/tau)), so the angle is
  // c t - c tau (1 - e^(-t/tau)). Exact at any step size, like the speed.
  const double command  = 400.;
  const double duration = 0.04;
  const double expected =
      command * duration -
      command * kTimeConstantUp * (1. - std::exp(-duration / kTimeConstantUp));

  for (const double dt : {1e-4, 1e-3, 4e-3}) {
    Motor motor(kMaxSpeed, kTimeConstantUp, kTimeConstantDown);
    motor.setCommand(command);
    const auto steps = static_cast<int>(std::lround(duration / dt));
    for (int i = 0; i < steps; ++i) {
      motor.step(dt);
    }
    CAPTURE(dt);
    CHECK(motor.angle() ==
          doctest::Approx(std::fmod(expected, 2. * M_PI)).epsilon(1e-9));
  }
}
