#include <doctest.h>

#include <minsnap_generator.h>
#include <types.h>

#include <Eigen/Core>

#include <algorithm>
#include <cmath>

namespace {

constexpr double kTol = 1e-9;

}  // namespace

TEST_CASE("past its end a trajectory holds a hover at the last point") {
  vola::trajectory_t traj;
  vola::state_t&     last = traj.states.emplace_back();
  last.time               = 0.;
  last.pos                = {1., 2., 3.};
  last.vel                = {0.1, 0., 0.};
  last.acc                = {0.2, 0., 0.};
  last.jerk               = {30., 0., 0.};
  last.yaw                = 0.5;
  last.yaw_rate           = 0.3;
  last.w                  = {0.4, -0.2, 0.1};

  // A held jerk is a body-rate demand that never ends; the drone settles off
  // the goal fighting it.
  const vola::state_t hover = traj.at_time(10.);
  CHECK(hover.pos.isApprox(last.pos));
  CHECK(hover.yaw == doctest::Approx(0.5));
  CHECK(hover.vel.isZero());
  CHECK(hover.acc.isZero());
  CHECK(hover.jerk.isZero());
  CHECK(hover.yaw_rate == doctest::Approx(0.));
  CHECK(hover.w.isZero());
}

TEST_CASE("a min-snap move starts and ends at rest with no jerk") {
  const Eigen::Vector3d start(1., -2., 1.5);
  const Eigen::Vector3d goal(5., 2., 1.5);
  const double          duration = 2.;

  const vola::trajectory_t traj =
      MinSnapGenerator{}.get_trajectory(start, goal, duration);
  REQUIRE(traj.states.size() == 201);

  const vola::state_t& first = traj.states.front();
  const vola::state_t& last  = traj.states.back();
  CHECK(first.time == doctest::Approx(0.));
  CHECK(last.time == doctest::Approx(duration));
  CHECK(first.pos.isApprox(start));
  CHECK(last.pos.isApprox(goal));

  // Jerk is what the drone's body rate follows: zero at the ends means it
  // arrives level and not rotating.
  for (const vola::state_t* end : {&first, &last}) {
    CHECK(end->vel.norm() < kTol);
    CHECK(end->acc.norm() < kTol);
    CHECK(end->jerk.norm() < kTol);
  }

  // Halfway there and at top speed: 35/16 of the average speed.
  const vola::state_t& mid = traj.states[100];
  CHECK(mid.pos.isApprox((start + goal) / 2.));
  CHECK(mid.vel.norm() ==
        doctest::Approx((goal - start).norm() / duration * 35. / 16.));
  CHECK(mid.acc.norm() < 1e-6);
}

TEST_CASE("a min-snap trajectory's derivatives are consistent") {
  const vola::trajectory_t traj = MinSnapGenerator{}.get_trajectory(
      Eigen::Vector3d::Zero(), Eigen::Vector3d(4., 0., 0.), 2., 1e-3);

  // Each derivative is the slope of the one before it.
  for (std::size_t i = 1; i + 1 < traj.states.size(); i += 97) {
    const vola::state_t& prev = traj.states[i - 1];
    const vola::state_t& next = traj.states[i + 1];
    const double         dt   = next.time - prev.time;
    const vola::state_t& s    = traj.states[i];
    CHECK(s.vel.x() ==
          doctest::Approx((next.pos.x() - prev.pos.x()) / dt).epsilon(1e-4));
    CHECK(s.acc.x() ==
          doctest::Approx((next.vel.x() - prev.vel.x()) / dt).epsilon(1e-4));
    CHECK(s.jerk.x() ==
          doctest::Approx((next.acc.x() - prev.acc.x()) / dt).epsilon(1e-3));
  }
}

namespace {

struct Peaks {
  double speed{0.};
  double accel{0.};
};

Peaks peaksOf(const vola::trajectory_t& traj) {
  Peaks peaks;
  for (const vola::state_t& s : traj.states) {
    peaks.speed = std::max(peaks.speed, s.vel.norm());
    peaks.accel = std::max(peaks.accel, s.acc.norm());
  }
  return peaks;
}

}  // namespace

TEST_CASE("a min-snap duration keeps the move within its speed and accel") {
  const double max_speed = 2.;
  const double max_accel = 4.;

  SUBCASE("a long move is set by speed") {
    const Eigen::Vector3d goal(8., 0., 0.);
    const double          duration =
        MinSnapGenerator::durationFor(goal.norm(), max_speed, max_accel);
    const Peaks peaks = peaksOf(MinSnapGenerator{}.get_trajectory(
        Eigen::Vector3d::Zero(), goal, duration, 1e-3));
    CHECK(peaks.speed == doctest::Approx(max_speed).epsilon(1e-3));
    CHECK(peaks.accel < max_accel);
  }

  SUBCASE("a short move is set by acceleration") {
    const Eigen::Vector3d goal(0.3, 0.4, 0.);
    const double          duration =
        MinSnapGenerator::durationFor(goal.norm(), max_speed, max_accel);
    const Peaks peaks = peaksOf(MinSnapGenerator{}.get_trajectory(
        Eigen::Vector3d::Zero(), goal, duration, 1e-3));
    CHECK(peaks.accel == doctest::Approx(max_accel).epsilon(1e-3));
    CHECK(peaks.speed < max_speed);
  }
}

TEST_CASE("between samples a trajectory interpolates") {
  vola::trajectory_t traj;
  traj.states.resize(2);
  vola::state_t& a = traj.states[0];
  a.time           = 0.;
  a.pos            = {0., 0., 1.};
  a.vel            = {1., 0., 0.};
  a.yaw            = 0.2;
  vola::state_t& b = traj.states[1];
  b.time           = 0.01;
  b.pos            = {0.01, 0., 1.};
  b.vel            = {1.2, 0., 0.};
  b.yaw            = 0.3;

  // A controller ticking near the sample rate would otherwise see the
  // reference stand still on one tick and jump two samples on the next.
  const vola::state_t mid = traj.at_time(0.0025);
  CHECK(mid.pos.x() == doctest::Approx(0.0025));
  CHECK(mid.vel.x() == doctest::Approx(1.05));
  CHECK(mid.yaw == doctest::Approx(0.225));
  CHECK(mid.time == doctest::Approx(0.0025));

  // Before the start it holds the first sample.
  CHECK(traj.at_time(-1.).pos.isApprox(a.pos));
}

TEST_CASE("interpolated yaw goes the short way across +-pi") {
  vola::trajectory_t traj;
  traj.states.resize(2);
  vola::state_t& a = traj.states[0];
  a.time           = 0.;
  a.yaw            = 3.1;
  vola::state_t& b = traj.states[1];
  b.time           = 1.;
  b.yaw            = -3.1;

  // 3.1 to -3.1 is 0.08 rad through pi, not 6.2 rad back through zero.
  const double yaw = traj.at_time(0.5).yaw;
  CHECK(std::abs(std::remainder(yaw - M_PI, 2. * M_PI)) < 1e-9);
}

TEST_CASE("between samples attitude interpolates along the shorter arc") {
  vola::trajectory_t traj;
  traj.states.resize(2);
  traj.states[0].time = 0.;
  traj.states[1].time = 1.;
  traj.states[1].rot =
      Eigen::AngleAxisd(M_PI / 2., Eigen::Vector3d::UnitZ()).toRotationMatrix();

  const Eigen::Matrix3d mid = traj.at_time(0.5).rot;
  CHECK(mid.isApprox(
      Eigen::AngleAxisd(M_PI / 4., Eigen::Vector3d::UnitZ()).toRotationMatrix(),
      1e-9));
}
