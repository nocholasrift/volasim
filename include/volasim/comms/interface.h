#ifndef VOLASIM_COMMS_INTERFACE_H
#define VOLASIM_COMMS_INTERFACE_H

// The sim's wire contract: where its sockets are and what goes over them.
// Other projects connect from the README's Interfaces table instead. Existing
// addresses, ports and topics never change, since those projects hard-code
// them; anything new goes on a new port. Header-only, with no ZMQ or
// protobuf, so the tests can include it.
//
// The sim binds every endpoint below; nodes only connect. Start order then
// doesn't matter, and the sim never needs to know which nodes exist.
//
// Every message on every socket is multipart and starts with a topic frame, so
// SUB-side prefix filtering works the same everywhere:
//
//   state    sim -> nodes   drone/<id>/state             [DroneState]
//                           drone/<id>/tf                [TFMessage]  dynamic
//                           drone/<id>/tf_static         [TFMessage]  re-sent periodically
//                           drone/<id>/goal              [Goal]       on change, re-sent periodically
//   sensors  sim -> nodes   drone/<id>/<sensor>/depth    [DepthCamera header] [raw uint16]
//   cmd      nodes -> sim   drone/<id>/cmd               [Thrust]
//                           drone/<id>/goal              [Goal]       a goal request
//   viz      nodes -> sim   drone/<id>/trajectory        [Trajectory] drawn as an overlay
//
// Separately, volasim's standalone controller (volasim-lee-control) owns one
// input of its own, which every planner connects to:
//
//   control  planner -> controller  drone/<id>/trajectory  [Trajectory]
//
// It isn't the sim's, but it lives here so volasim's own planner and controller
// agree on it. Planners also send each trajectory to the sim's viz socket.
//
// No rates are part of the contract. Topics re-sent "periodically" exist for
// nodes that start late: ZMQ PUB/SUB has no latching, so a one-shot message
// sent before a node connected would never reach it.
//
// What nodes exchange among themselves (a planner's trajectory to a
// controller, say) is not part of this contract.

#include <charconv>
#include <cstdint>
#include <cstdlib>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace volasim {

namespace endpoints {

enum class Socket : std::uint8_t {
  kState,
  kSensors,
  kCmd,
  kViz,
  kControl,  // the controller's, not the sim's; see the top of this file
};

struct Address {
  const char* ipc;  // same-host path
  int         tcp_port;
};

constexpr Address address(Socket socket) {
  switch (socket) {
    case Socket::kState:
      return {"ipc:///tmp/volasim_state", 5556};
    case Socket::kSensors:
      return {"ipc:///tmp/volasim_cloud", 5559};
    case Socket::kCmd:
      return {"ipc:///tmp/volasim_cmd", 5557};
    case Socket::kViz:
      return {"ipc:///tmp/volasim_viz", 5560};
    case Socket::kControl:
      return {"ipc:///tmp/volasim_control", 5562};
  }
  return {"", 0};
}

// The socket's owner binds both, so same-host nodes use ipc and nodes in a
// container or on another host use tcp.
inline std::vector<std::string> bindAddresses(Socket socket) {
  const Address addr = address(socket);
  return {addr.ipc, "tcp://*:" + std::to_string(addr.tcp_port)};
}

// Where a node connects: ipc by default, or tcp to $VOLASIM_SIM_HOST when that
// is set (a node in a container reaching a sim on the host, for instance).
inline std::string connectAddress(Socket socket) {
  const Address addr = address(socket);
  const char*   host = std::getenv("VOLASIM_SIM_HOST");
  if (host == nullptr || *host == '\0') {
    return addr.ipc;
  }
  return "tcp://" + std::string(host) + ":" + std::to_string(addr.tcp_port);
}

}  // namespace endpoints

namespace topics {

inline std::string drone(std::uint32_t drone_id) {
  return "drone/" + std::to_string(drone_id);
}

inline std::string state(std::uint32_t drone_id) {
  return drone(drone_id) + "/state";
}

// Each sensor gets its own depth topic, keyed by its unique name within the
// drone, so two sensors on one drone are distinct streams. On a shared topic a
// single downstream PointCloud2 topic would flicker between them.
inline std::string depth(std::uint32_t      drone_id,
                         const std::string& sensor_name) {
  return drone(drone_id) + "/" + sensor_name + "/depth";
}

// "drone/<id>/tf" is a byte-prefix of "drone/<id>/tf_static", so a SUB prefix
// filter on tf also catches tf_static. Route on the exact topic instead.
inline std::string tf(std::uint32_t drone_id) {
  return drone(drone_id) + "/tf";
}

inline std::string tfStatic(std::uint32_t drone_id) {
  return drone(drone_id) + "/tf_static";
}

inline std::string goal(std::uint32_t drone_id) {
  return drone(drone_id) + "/goal";
}

inline std::string cmd(std::uint32_t drone_id) {
  return drone(drone_id) + "/cmd";
}

inline std::string trajectory(std::uint32_t drone_id) {
  return drone(drone_id) + "/trajectory";
}

// A drone topic split into its id and the stream after it, e.g.
// "drone/3/front/depth" -> {3, "front/depth"}. The stream views into the topic
// passed in, so it must not outlive it.
struct DroneTopic {
  std::uint32_t    drone_id;
  std::string_view stream;
};

inline std::optional<DroneTopic> parse(std::string_view topic) {
  constexpr std::string_view kPrefix = "drone/";
  if (topic.substr(0, kPrefix.size()) != kPrefix) {
    return std::nullopt;
  }
  topic.remove_prefix(kPrefix.size());

  const std::size_t slash = topic.find('/');
  if (slash == std::string_view::npos || slash == 0 ||
      slash + 1 == topic.size()) {
    return std::nullopt;
  }

  std::uint32_t drone_id  = 0;
  const char*   begin     = topic.data();
  const char*   end       = topic.data() + slash;
  const auto [ptr, error] = std::from_chars(begin, end, drone_id);
  if (error != std::errc() || ptr != end) {
    return std::nullopt;
  }

  return DroneTopic{drone_id, topic.substr(slash + 1)};
}

}  // namespace topics

}  // namespace volasim

#endif  // VOLASIM_COMMS_INTERFACE_H
