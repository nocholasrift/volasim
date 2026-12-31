
/*
 * This example creates an SDL window and renderer, and then draws some
 * rectangles to it every frame.
 *
 * This code is public domain. Feel free to use it for any purpose!
 */

#include <thread>
#define SDL_MAIN_USE_CALLBACKS 1 /* use the callbacks instead of main() */
#include <volasim/args.h>
#include <volasim/asset_root.h>
#include <volasim/comms/frames.h>
#include <volasim/comms/interface.h>
#include <volasim/comms/overlay_convert.h>
#include <volasim/comms/zmq_server.h>
#include <volasim/sensors/sensor_handoff.h>
#include <volasim/simulation/simulation.h>
#include <volasim_msgs/Goal.pb.h>
#include <volasim_msgs/Thrust.pb.h>
#include <volasim_msgs/Trajectory.pb.h>

#ifdef USE_APPLE_OPENGL_HEADERS
#include <GLUT/glut.h>
#include <OpenGL/glu.h>
#else
#include <GL/glu.h>
#include <GL/glut.h>
#endif
#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>
#include <SDL3/SDL_opengl.h>

#include <math.h>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <set>

// possibly add mutex to a SimState struct if needed in the future
// removes the global variable here...
std::thread t1;

Simulation& sim    = Simulation::getInstance();
ZMQServer&  server = ZMQServer::getInstance();

namespace {

void publishGoal(const DroneGoal& goal) {
  volasim_msgs::Goal    msg;
  volasim_msgs::Header* header = msg.mutable_header();
  header->set_stamp_ns(std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::system_clock::now().time_since_epoch())
                           .count());
  header->set_drone_id(goal.drone_id);
  header->set_frame_id(volasim::frames::odom(goal.drone_id));

  volasim_msgs::Odometry_Position* position = msg.mutable_position();
  position->set_x(goal.pose.x);
  position->set_y(goal.pose.y);
  position->set_z(goal.pose.z);
  msg.set_yaw(goal.pose.yaw);
  msg.set_seq(goal.seq);

  std::string bytes;
  if (!msg.SerializeToString(&bytes)) {
    std::cerr << "[comms] failed to serialize goal for drone " << goal.drone_id
              << "\n";
    return;
  }
  server.publishState(volasim::topics::goal(goal.drone_id), bytes);
}

// Only a command that parses, with every value finite, counts as one: anything
// else would keep the drone's watchdog fed while flying it on garbage, and a
// NaN thrust clamps to full thrust.
bool validThrust(const std::string& payload) {
  volasim_msgs::Thrust msg;
  return msg.ParseFromString(payload) && std::isfinite(msg.f1()) &&
         std::isfinite(msg.f2()) && std::isfinite(msg.f3()) &&
         std::isfinite(msg.f4());
}

// Drains everything waiting on the cmd socket. Only the newest command per
// drone survives to the next physics step, so a burst costs nothing extra.
void handleCommands() {
  std::string topic;
  std::string payload;
  while (server.receiveCommand(topic, payload)) {
    const auto parsed = volasim::topics::parse(topic);
    if (!parsed) {
      continue;
    }

    if (parsed->stream == "cmd") {
      if (!validThrust(payload)) {
        // Commands arrive at the controller's rate, so this is said once.
        static std::set<std::uint32_t> warned;
        if (warned.insert(parsed->drone_id).second) {
          std::cerr << "[comms] drone " << parsed->drone_id
                    << ": ignoring commands that aren't a valid, finite "
                       "Thrust\n";
        }
        continue;
      }
      sim.setInput(parsed->drone_id, payload);
    } else if (parsed->stream == "goal") {
      volasim_msgs::Goal goal;
      if (!goal.ParseFromString(payload)) {
        std::cerr << "[comms] failed to parse goal request for drone "
                  << parsed->drone_id << "\n";
        continue;
      }
      // The request's seq is ignored: the sim assigns it.
      sim.requestGoal(parsed->drone_id,
                      {goal.position().x(), goal.position().y(),
                       goal.position().z(), goal.yaw()});
    }
  }
}

void handleViz() {
  std::string topic;
  std::string payload;
  while (server.receiveViz(topic, payload)) {
    const auto parsed = volasim::topics::parse(topic);
    if (!parsed || parsed->stream != "trajectory") {
      continue;
    }

    volasim_msgs::Trajectory traj_proto;
    if (!traj_proto.ParseFromString(payload)) {
      std::cerr << "[overlay] failed to parse trajectory proto ("
                << payload.size() << " bytes)\n";
      continue;
    }

    sim.submitOverlay(volasim::topics::trajectory(parsed->drone_id),
                      volasim::overlay::fromProto(traj_proto));
  }
}

}  // namespace

/* This function runs once at startup. */
SDL_AppResult SDL_AppInit(void** appstate, int argc, char* argv[]) {
  Args args;
  try {
    args = parseArgs(argc, argv);
  } catch (const std::exception& e) {
    std::cerr << "[volasim] " << e.what() << "\n";
    return SDL_APP_FAILURE;
  }

  // Started by name from some other directory: run from the build's copy of
  // the assets instead, so world files resolve.
  const std::filesystem::path cwd = std::filesystem::current_path();
  if (const char* exe_dir = SDL_GetBasePath()) {
    if (const auto root = volasim::assetRoot(cwd, exe_dir)) {
      args.world_path = volasim::resolveWorldPath(args.world_path, cwd);
      std::error_code error;
      std::filesystem::current_path(*root, error);
      if (error) {
        std::cerr << "[volasim] could not move to " << *root << ": "
                  << error.message() << "\n";
      } else {
        std::cout << "[volasim] no definitions/ in " << cwd << ", using "
                  << *root << "\n";
      }
    }
  }

  t1 = std::thread([&]() {
    // block until the world is loaded and physics is running before publishing
    sim.waitUntilRunning();
    auto next_time = std::chrono::steady_clock::now();

    // Static tf and the current goals rarely change, so they are re-sent at a
    // low rate purely so a node that connects late still receives them (ZMQ
    // PUB/SUB does not latch).
    constexpr auto kResendPeriod = std::chrono::seconds(1);
    auto           next_resend   = std::chrono::steady_clock::now();
    while (sim.isRunning()) {
      // one message per drone; the topic carries the drone id so subscribers
      // filter by drone/<id>/ in the ZMQ layer
      for (const auto& [drone_id, state_bytes] : sim.getSimState()) {
        server.publishState(volasim::topics::state(drone_id), state_bytes);
      }

      // dynamic tf (odom -> base_link) every tick, on the fast socket
      for (const auto& [drone_id, tf_bytes] : sim.getTransforms()) {
        server.publishState(volasim::topics::tf(drone_id), tf_bytes);
      }

      // a new goal goes out at once rather than waiting for the next resend
      for (const DroneGoal& goal : sim.goals().takeChanged()) {
        publishGoal(goal);
      }

      const auto now = std::chrono::steady_clock::now();
      if (now >= next_resend) {
        for (const auto& [drone_id, tf_bytes] : sim.getStaticTransforms()) {
          server.publishState(volasim::topics::tfStatic(drone_id), tf_bytes);
        }
        for (const DroneGoal& goal : sim.goals().all()) {
          publishGoal(goal);
        }
        next_resend = now + kResendPeriod;
      }

      for (SensorFrame& frame : sim.drainSensorFrames()) {
        zmq::message_t payload(frame.payload.data(), frame.payload.size());
        server.publishSensor(frame.topic, frame.header, std::move(payload));
      }

      next_time =
          std::chrono::steady_clock::now() + std::chrono::microseconds(2000);
      std::this_thread::sleep_until(next_time);

      handleCommands();
      handleViz();
    }
  });
  return sim.initSDL(appstate, argc, argv, args);
}

/* This function runs when a new event (mouse input, keypresses, etc) occurs. */
SDL_AppResult SDL_AppEvent(void* appstate, SDL_Event* event) {
  return sim.SDLEvent(appstate, event);
}

/* This function runs once per frame, and is the heart of the program. */
SDL_AppResult SDL_AppIterate(void* appstate) {
  return sim.update(appstate);
}

/* This function runs once at shutdown. */
void SDL_AppQuit(void* appstate, SDL_AppResult result) {
  sim.quitSDL(appstate, result);

  // SDL runs this even when init failed, so the thread may never have started
  if (t1.joinable()) {
    t1.join();
  }
}
