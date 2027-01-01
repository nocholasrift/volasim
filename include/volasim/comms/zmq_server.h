#ifndef ZMQ_SERVER_H
#define ZMQ_SERVER_H

#include <volasim/types.h>

#include <zmq.hpp>

#include <string>

// The sim's side of the wire contract in volasim/comms/interface.h: it binds
// every socket there, so nodes only ever connect.
class ZMQServer {
 public:
  static ZMQServer& getInstance() {
    static ZMQServer instance;
    return instance;
  }

  // Small, frequent per-drone streams: [topic][serialized message].
  void publishState(const std::string& topic, const std::string& bytes);

  // Bulk sensor data: [topic][serialized header][raw payload] on the sensor
  // socket. The payload is moved in so a large buffer reaches the wire without
  // an extra copy.
  void publishSensor(const std::string& topic, const std::string& header_bytes,
                     zmq::message_t&& payload);

  // Non-blocking. Each returns false once nothing is waiting, so callers drain
  // with a while loop. A message that isn't [topic][payload] is dropped.
  bool receiveCommand(std::string& topic, std::string& payload);
  bool receiveViz(std::string& topic, std::string& payload);

 private:
  ZMQServer();

  zmq::context_t context_;

  // Small, high-rate state (IMU, odom) is kept off the sensor socket so a
  // multi-MB frame never head-of-line-blocks it.
  zmq::socket_t state_publisher_;
  // Bulk sensor frames. A low send-HWM lets old frames drop under backpressure
  // rather than queueing — a lagging consumer gets the newest cloud, not a
  // growing backlog. (ZMQ_CONFLATE would do this too but only for single-part
  // messages, and these are multipart.)
  zmq::socket_t sensor_publisher_;
  zmq::socket_t cmd_subscriber_;
  zmq::socket_t viz_subscriber_;
};

#endif
