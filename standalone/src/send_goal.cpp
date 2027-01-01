// Sends a goal request to the sim, as the GUI's command pane does. For scripts;
// the pane is the everyday way to set a goal.

#include "drone_id.h"

#include <volasim/comms/interface.h>
#include <volasim_msgs/Goal.pb.h>
#include <zmq.hpp>

#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

[[noreturn]] void usage() {
  std::cerr
      << "usage: volasim-send-goal [--drone-id N] <x> <y> <z> [yaw_deg]\n";
  std::exit(2);
}

// Goal fields are floats, and narrowing a double past the float range gives a
// non-finite goal that the sim refuses without telling the sender.
double number(const std::string& text) {
  std::size_t  consumed = 0;
  const double value    = std::stod(text, &consumed);
  if (consumed != text.size() || !std::isfinite(value) ||
      std::abs(value) > std::numeric_limits<float>::max()) {
    throw std::invalid_argument(text);
  }
  return value;
}

}  // namespace

int main(int argc, char* argv[]) {
  std::uint32_t       drone_id = 0;
  std::vector<double> values;

  try {
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--drone-id") {
        if (i + 1 >= argc) {
          usage();
        }
        const std::optional<std::uint32_t> id =
            volasim::parseDroneId(argv[++i]);
        if (!id) {
          usage();
        }
        drone_id = *id;
      } else {
        values.push_back(number(arg));
      }
    }
  } catch (const std::exception&) {
    usage();
  }

  if (values.size() != 3 && values.size() != 4) {
    usage();
  }

  volasim_msgs::Goal goal;
  goal.mutable_position()->set_x(static_cast<float>(values[0]));
  goal.mutable_position()->set_y(static_cast<float>(values[1]));
  goal.mutable_position()->set_z(static_cast<float>(values[2]));
  const double yaw_deg = values.size() == 4 ? values[3] : 0.;
  goal.set_yaw(static_cast<float>(yaw_deg * M_PI / 180.));

  std::string bytes;
  if (!goal.SerializeToString(&bytes)) {
    std::cerr << "[volasim-send-goal] failed to serialize the goal\n";
    return 1;
  }

  zmq::context_t ctx(1);
  zmq::socket_t  pub(ctx, zmq::socket_type::pub);
  pub.connect(
      volasim::endpoints::connectAddress(volasim::endpoints::Socket::kCmd));

  // A PUB socket drops whatever it sends before its connection is up, and
  // connecting is asynchronous. A one-shot sender has nothing else to wait on.
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  const std::string topic = volasim::topics::goal(drone_id);
  pub.send(zmq::buffer(topic), zmq::send_flags::sndmore);
  pub.send(zmq::buffer(bytes), zmq::send_flags::none);

  std::cout << "[volasim-send-goal] drone " << drone_id << ": " << values[0]
            << " " << values[1] << " " << values[2] << ", yaw " << yaw_deg
            << " deg\n";
  return 0;
}
