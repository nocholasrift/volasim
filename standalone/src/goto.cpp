// volasim-goto: the default planner. It turns each goal the sim publishes into
// a minimum-snap trajectory straight there, and sends it to the controller and to
// the sim's viz socket. It does no obstacle avoidance; swap in a real planner
// for that, which plugs in the same way.

#include "drone_id.h"
#include "minsnap_generator.h"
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

#include <algorithm>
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

// A planner's choices, not the vehicle's limits: the sim models no drag, so
// the drone has no top speed of its own, and it could out-accelerate these
// several times over. Each trajectory takes as long as the tightest of them
// needs.
struct Limits {
  double max_speed{2.};      // m/s
  double max_accel{4.};      // m/s^2; about 22 degrees of tilt
  double max_yaw_rate{1.5};  // rad/s
};

// Even a move of nothing gets a trajectory the controller can hold.
constexpr double kMinDurationS = 0.5;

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
            << "usage: volasim-goto [--drone-id N] [--max-speed M_PER_S]\n"
            << "                    [--max-accel M_PER_S2] [--max-yaw-rate "
               "RAD_PER_S]\n";
  std::exit(2);
}

double positive(const std::string& flag, const std::string& value) {
  std::size_t consumed = 0;
  double      number   = 0.;
  try {
    number = std::stod(value, &consumed);
  } catch (const std::exception&) {
    consumed = 0;
  }
  if (consumed != value.size() || !std::isfinite(number) || !(number > 0.)) {
    usage(flag + " expects a positive number, got '" + value + "'");
  }
  return number;
}

struct Options {
  std::uint32_t drone_id{0};
  Limits        limits;
};

Options parseOptions(int argc, char* argv[]) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg != "--drone-id" && arg != "--max-speed" && arg != "--max-accel" &&
        arg != "--max-yaw-rate") {
      usage("unknown option " + arg);
    }
    if (i + 1 >= argc) {
      usage(arg + " needs a value");
    }

    const std::string value = argv[++i];
    if (arg == "--drone-id") {
      const std::optional<std::uint32_t> id = volasim::parseDroneId(value);
      if (!id) {
        usage("--drone-id expects a drone id (0 to 4294967295), got '" + value +
              "'");
      }
      options.drone_id = *id;
    } else if (arg == "--max-speed") {
      options.limits.max_speed = positive(arg, value);
    } else if (arg == "--max-accel") {
      options.limits.max_accel = positive(arg, value);
    } else {
      options.limits.max_yaw_rate = positive(arg, value);
    }
  }
  return options;
}

}  // namespace

int main(int argc, char* argv[]) {
  using volasim::endpoints::connectAddress;
  using volasim::endpoints::Socket;

  const Options       options  = parseOptions(argc, argv);
  const std::uint32_t drone_id = options.drone_id;
  const Limits&       limits   = options.limits;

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

  BLACKBOX_INFO << "planning min-snap trajectories to drone " << drone_id
                << "'s goals, at most " << limits.max_speed << " m/s, "
                << limits.max_accel << " m/s^2, " << limits.max_yaw_rate
                << " rad/s of yaw";

  MinSnapGenerator    generator;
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
    // Yaw eases from the current heading the short way round, on the same
    // min-snap profile. A step straight to the goal's yaw would make the Lee
    // controller fly a turn of over 90 degrees as the opposite heading.
    const double turn = std::remainder(goal.yaw() - pose->yaw, 2. * M_PI);

    const double distance = (target - pose->position).norm();
    const double duration =
        std::max({MinSnapGenerator::durationFor(distance, limits.max_speed,
                                                limits.max_accel),
                  MinSnapGenerator::kPeakSpeedFactor * std::abs(turn) /
                      limits.max_yaw_rate,
                  kMinDurationS});

    vola::trajectory_t traj =
        generator.get_trajectory(pose->position, target, duration);
    const vola::trajectory_t heading = generator.get_trajectory(
        Eigen::Vector3d(pose->yaw, 0., 0.),
        Eigen::Vector3d(pose->yaw + turn, 0., 0.), duration);
    for (std::size_t i = 0; i < traj.states.size(); ++i) {
      traj.states[i].yaw      = heading.states[i].pos.x();
      traj.states[i].yaw_rate = heading.states[i].vel.x();
    }

    traj_pub.send(toProto(traj, drone_id));
    BLACKBOX_INFO << "new goal: min-snap trajectory to " << target.transpose()
                  << ", yaw " << goal.yaw() << ", " << duration << " s";
  }

  blackbox::shutdown();
  return 0;
}
