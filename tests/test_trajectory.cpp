#include <doctest.h>

#include <types.h>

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

  // A held jerk is a body-rate demand that never ends; the drone settles off
  // the goal fighting it.
  const vola::state_t hover = traj.at_time(10.);
  CHECK(hover.pos.isApprox(last.pos));
  CHECK(hover.yaw == doctest::Approx(0.5));
  CHECK(hover.vel.isZero());
  CHECK(hover.acc.isZero());
  CHECK(hover.jerk.isZero());
  CHECK(hover.yaw_rate == doctest::Approx(0.));
}
