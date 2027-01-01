// volasim-goto: the default planner. It turns each goal the sim publishes into
// a min-jerk trajectory straight there, and sends it to the controller and to
// the sim's viz socket. It does no obstacle avoidance; swap in a real planner
// for that, which plugs in the same way.

#include "drone_id.h"
#include "minjerk_generator.h"
#include "types.h"
#include "zmq_topic.h"

#include <volasim/comms/frames.h>
#include <volasim/comms/interface.h>
#include <volasim_msgs/DroneState.pb.h>
#include <volasim_msgs/Goal.pb.h>
#include <volasim_msgs/Trajectory.pb.h>

#include <blackbox/blackbox.h>
#include <Eigen/Core>
#include <zmq.hpp>

#include <array>
#include <atomic>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <optional>
#include <stdexcept>
#include <string>

namespace {

// How long each trajectory takes, start to finish.
constexpr double kDurationS = 2.0;

std::atomic_bool g_running{true};

// Where the drone is, from its latest state.
struct Pose {
  Eigen::Vector3d position;
  double          yaw;  // heading, as the Lee controller measures it
};

Pose poseOf(const volasim_msgs::DroneState& state) {
  const auto& p = state.odom().position();
  const auto& q = state.odom().orientation();
  // atan2(R(1,0), R(0,0)) of the body rotation
  const double yaw = std::atan2(2. * (q.w() * q.z() + q.x() * q.y()),
                                1. - 2. * (q.y() * q.y() + q.z() * q.z()));
  return {Eigen::Vector3d(p.x(), p.y(), p.z()), yaw};
}

void onSignal(int /*signal*/) {
  g_running = false;
}

void setVec3(volasim_msgs::TrajectoryPoint::Vec3* out,
             const Eigen::Vector3d&               v) {
  out->set_x(v.x());
  out->set_y(v.y());
  out->set_z(v.z());
}

volasim_msgs::Trajectory toProto(const vola::trajectory_t& traj,
                                 std::uint32_t             drone_id) {
  volasim_msgs::Trajectory msg;
  volasim_msgs::Header*    header = msg.mutable_header();
  header->set_stamp_ns(blackbox::nowNs());
  header->set_drone_id(drone_id);
  header->set_frame_id(volasim::frames::odom(drone_id));

  for (const vola::state_t& state : traj.states) {
    volasim_msgs::TrajectoryPoint* point = msg.add_points();
    setVec3(point->mutable_pos(), state.pos);
    setVec3(point->mutable_vel(), state.vel);
    setVec3(point->mutable_acc(), state.acc);
    setVec3(point->mutable_jerk(), state.jerk);
    point->set_yaw(state.yaw);
    point->set_yaw_dot(state.yaw_rate);
    point->set_time(state.time);
  }
  return msg;
}

[[noreturn]] void usage(const std::string& error) {
  std::cerr << "volasim-goto: " << error << "\n"
            << "usage: volasim-goto [--drone-id N]\n";
  std::exit(2);
}

std::uint32_t parseDroneId(int argc, char* argv[]) {
  std::uint32_t drone_id = 0;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg != "--drone-id") {
      usage("unknown option " + arg);
    }
    if (i + 1 >= argc) {
      usage(arg + " needs a value");
    }

    const std::string                  value = argv[++i];
    const std::optional<std::uint32_t> id    = volasim::parseDroneId(value);
    if (!id) {
      usage("--drone-id expects a drone id (0 to 4294967295), got '" + value +
            "'");
    }
    drone_id = *id;
  }
  return drone_id;
}

}  // namespace

int main(int argc, char* argv[]) {
  using volasim::endpoints::connectAddress;
  using volasim::endpoints::Socket;

  const std::uint32_t drone_id = parseDroneId(argc, argv);

  blackbox::init("volasim-goto");
  std::signal(SIGINT, onSignal);
  std::signal(SIGTERM, onSignal);

  zmq::context_t ctx(1);

  // This drone's state and goals.
  zmq::socket_t sim_sub(ctx, zmq::socket_type::sub);
  sim_sub.connect(connectAddress(Socket::kState));
  sim_sub.set(zmq::sockopt::subscribe, volasim::topics::drone(drone_id) + "/");
  sim_sub.set(zmq::sockopt::rcvtimeo, 100);

  // One socket feeds both the controller and the sim's overlay.
  blackbox::Publisher traj_pub(ctx, volasim::topics::trajectory(drone_id),
                               blackbox::Publisher::Framing::TopicAndPayload);
  traj_pub.connect(connectAddress(Socket::kControl));
  traj_pub.connect(connectAddress(Socket::kViz));

  BLACKBOX_INFO << "planning min-jerk trajectories to drone " << drone_id
                << "'s goals";

  MinJerkGenerator    generator;
  std::optional<Pose> pose;
  // The sim re-sends its current goal periodically, so a goal is planned only
  // when it differs from the last one planned for. A re-send carries the same
  // floats, so comparing them exactly is enough.
  std::optional<std::array<float, 4>> last_goal;

  std::string    topic;
  zmq::message_t payload;
  while (g_running.load()) {
    if (!receiveTopicAndPayload(sim_sub, topic, payload)) {
      continue;
    }

    const auto parsed = volasim::topics::parse(topic);
    if (!parsed) {
      continue;
    }

    if (parsed->stream == "state") {
      volasim_msgs::DroneState state;
      if (state.ParseFromArray(payload.data(),
                               static_cast<int>(payload.size()))) {
        pose = poseOf(state);
      }
      continue;
    }

    if (parsed->stream != "goal") {
      continue;
    }

    volasim_msgs::Goal goal;
    if (!goal.ParseFromArray(payload.data(),
                             static_cast<int>(payload.size()))) {
      continue;
    }
    const std::array<float, 4> requested{goal.position().x(),
                                         goal.position().y(),
                                         goal.position().z(), goal.yaw()};
    // Left unplanned until there is a position to plan from; the sim re-sends
    // the goal, so it is picked up then.
    if (requested == last_goal || !pose) {
      continue;
    }
    last_goal = requested;

    const Eigen::Vector3d target(goal.position().x(), goal.position().y(),
                                 goal.position().z());
    vola::trajectory_t    traj =
        generator.get_trajectory(pose->position, target, kDurationS);

    // Yaw eases from the current heading the short way round, on the same
    // min-jerk profile. A step straight to the goal's yaw would make the Lee
    // controller fly a turn of over 90 degrees as the opposite heading.
    const double turn = std::remainder(goal.yaw() - pose->yaw, 2. * M_PI);
    const vola::trajectory_t heading = generator.get_trajectory(
        Eigen::Vector3d(pose->yaw, 0., 0.),
        Eigen::Vector3d(pose->yaw + turn, 0., 0.), kDurationS);
    for (std::size_t i = 0; i < traj.states.size(); ++i) {
      traj.states[i].yaw      = heading.states[i].pos.x();
      traj.states[i].yaw_rate = heading.states[i].vel.x();
    }

    traj_pub.send(toProto(traj, drone_id));
    BLACKBOX_INFO << "new goal: min-jerk trajectory to " << target.transpose()
                  << ", yaw " << goal.yaw();
  }

  blackbox::shutdown();
  return 0;
}
