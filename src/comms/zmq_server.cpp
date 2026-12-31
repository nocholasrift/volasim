#include <volasim/comms/zmq_server.h>

#include <volasim/comms/interface.h>

#include <zmq.hpp>

#include <stdexcept>

namespace {

using volasim::endpoints::Socket;

void bindAll(zmq::socket_t& socket, Socket which) {
  for (const std::string& address : volasim::endpoints::bindAddresses(which)) {
    socket.bind(address);
  }
}

bool receiveTopicAndPayload(zmq::socket_t& socket, std::string& topic,
                            std::string& payload) {
  zmq::message_t topic_frame;
  while (socket.recv(topic_frame, zmq::recv_flags::dontwait)) {
    // The rest of a multipart message arrives with its first frame, so these
    // receives never wait.
    bool well_formed = topic_frame.more();
    if (well_formed) {
      zmq::message_t payload_frame;
      (void)socket.recv(payload_frame, zmq::recv_flags::none);
      payload.assign(static_cast<const char*>(payload_frame.data()),
                     payload_frame.size());
      well_formed = !payload_frame.more();
    }

    // Discard whatever is left of a malformed message so the next receive
    // starts on a topic frame.
    zmq::message_t extra;
    while (socket.get(zmq::sockopt::rcvmore)) {
      (void)socket.recv(extra, zmq::recv_flags::none);
    }

    if (well_formed) {
      topic.assign(static_cast<const char*>(topic_frame.data()),
                   topic_frame.size());
      return true;
    }
  }

  return false;
}

}  // namespace

ZMQServer::ZMQServer()
    : context_(1),
      state_publisher_(context_, zmq::socket_type::pub),
      sensor_publisher_(context_, zmq::socket_type::pub),
      cmd_subscriber_(context_, zmq::socket_type::sub),
      viz_subscriber_(context_, zmq::socket_type::sub) {
  try {
    bindAll(state_publisher_, Socket::kState);

    // Small queue so a slow cloud consumer drops stale frames instead of
    // building lag; must be set before bind() to take effect. The bound is a
    // few frames rather than one so several sensors sharing this socket each
    // keep their latest cloud instead of contending for a single slot.
    sensor_publisher_.set(zmq::sockopt::sndhwm, 6);
    bindAll(sensor_publisher_, Socket::kSensors);

    cmd_subscriber_.set(zmq::sockopt::subscribe, "");
    bindAll(cmd_subscriber_, Socket::kCmd);

    viz_subscriber_.set(zmq::sockopt::subscribe, "");
    bindAll(viz_subscriber_, Socket::kViz);
  } catch (const zmq::error_t& e) {
    // Most likely a node from before the sim owned its inputs, still binding
    // the cmd or viz port itself.
    throw std::runtime_error("Failed to initialize ZMQ server: " +
                             std::string(e.what()));
  }
}

void ZMQServer::publishState(const std::string& topic,
                             const std::string& bytes) {
  state_publisher_.send(zmq::buffer(topic), zmq::send_flags::sndmore);
  state_publisher_.send(zmq::buffer(bytes), zmq::send_flags::none);
}

void ZMQServer::publishSensor(const std::string& topic,
                              const std::string& header_bytes,
                              zmq::message_t&&   payload) {
  sensor_publisher_.send(zmq::buffer(topic), zmq::send_flags::sndmore);
  sensor_publisher_.send(zmq::buffer(header_bytes), zmq::send_flags::sndmore);
  sensor_publisher_.send(std::move(payload), zmq::send_flags::none);
}

bool ZMQServer::receiveCommand(std::string& topic, std::string& payload) {
  return receiveTopicAndPayload(cmd_subscriber_, topic, payload);
}

bool ZMQServer::receiveViz(std::string& topic, std::string& payload) {
  return receiveTopicAndPayload(viz_subscriber_, topic, payload);
}
