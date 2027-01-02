#include <doctest.h>

#include <volasim/vehicles/motor.h>

#include <cmath>
#include <limits>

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

TEST_CASE("a command that isn't a number stops the motor") {
  Motor motor(kMaxSpeed, kTimeConstantUp, kTimeConstantDown);
  motor.setCommand(400.);
  speedAfter(motor, 0.1, 1e-3);

  motor.setCommand(std::numeric_limits<double>::quiet_NaN());
  CHECK(motor.command() == doctest::Approx(0.));
  speedAfter(motor, 0.01, 1e-3);
  CHECK(std::isfinite(motor.speed()));

  // and it recovers on the next good command
  motor.setCommand(400.);
  CHECK(speedAfter(motor, 0.3, 1e-3) == doctest::Approx(400.).epsilon(1e-3));
}

TEST_CASE("a step's mean squared speed is exact, however long the step") {
  // One 33 ms step of spin-up from rest, against the integral of
  // (c (1 - e^(-t/tau)))^2 taken numerically, independent of the motor.
  const double command = 400.;
  const double dt      = 0.033;
  double       numeric = 0.;
  const int    slices  = 200000;
  for (int i = 0; i < slices; ++i) {
    const double t      = (i + 0.5) * dt / slices;
    const double speed  = command * (1. - std::exp(-t / kTimeConstantUp));
    numeric            += speed * speed / slices;
  }

  Motor motor(kMaxSpeed, kTimeConstantUp, kTimeConstantDown);
  motor.setCommand(command);
  motor.step(dt);
  CHECK(motor.meanSquareSpeed() == doctest::Approx(numeric).epsilon(1e-8));
  // Well below the end-of-step speed squared, which would drop the lag.
  CHECK(motor.meanSquareSpeed() < 0.8 * motor.speed() * motor.speed());
}

TEST_CASE("the thrust impulse doesn't depend on the physics rate") {
  // Thrust goes with speed squared, so the impulse over a held command is
  // the sum of mean squared speed times dt: the same at 30 Hz as at 10 kHz.
  const auto impulse = [](double dt) {
    Motor motor(kMaxSpeed, kTimeConstantUp, kTimeConstantDown);
    motor.setCommand(500.);
    double     total = 0.;
    const long steps = std::lround(0.066 / dt);
    for (long i = 0; i < steps; ++i) {
      motor.step(dt);
      total += motor.meanSquareSpeed() * dt;
    }
    return total;
  };
  CHECK(impulse(0.033) == doctest::Approx(impulse(1e-4)).epsilon(1e-9));
}

TEST_CASE("a motor stays exact when the step size changes") {
  // Ten 1 ms steps then five 4 ms: still c (1 - e^(-t/tau)) at t = 30 ms.
  Motor motor(kMaxSpeed, kTimeConstantUp, kTimeConstantDown);
  motor.setCommand(400.);
  speedAfter(motor, 0.010, 1e-3);
  speedAfter(motor, 0.020, 4e-3);
  CHECK(motor.speed() ==
        doctest::Approx(400. * (1. - std::exp(-0.03 / kTimeConstantUp)))
            .epsilon(1e-12));
}

TEST_CASE("a step much shorter than the time constant keeps its mean square") {
  // 1 us against 0.5 s: 1 - exp(-x) cancels to noise here, and once gave a
  // negative mean square. From rest the speed is about c t / tau, so the mean
  // of its square over the step is c^2 dt^2 / (3 tau^2).
  const double command = 500.;
  const double tau     = 0.5;
  const double dt      = 1e-6;
  Motor        motor(838., tau, tau);
  motor.setCommand(command);
  motor.step(dt);
  CHECK(motor.meanSquareSpeed() >= 0.);
  // As a ratio: doctest's Approx has an absolute floor of about epsilon, so
  // it would call any two values this small equal.
  const double expected = command * command * dt * dt / (3. * tau * tau);
  CHECK(motor.meanSquareSpeed() / expected ==
        doctest::Approx(1.).epsilon(1e-3));
}
