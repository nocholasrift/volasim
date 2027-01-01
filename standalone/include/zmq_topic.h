#ifndef STANDALONE_ZMQ_TOPIC_H
#define STANDALONE_ZMQ_TOPIC_H

#include <zmq.hpp>

#include <cerrno>
#include <string>

// Receives one [topic][payload] message, waiting up to the socket's rcvtimeo.
// Returns false on timeout, when a signal interrupts the wait (so the caller's
// loop can check whether it was told to stop), or for a message of any other
// shape, which is discarded whole so the next receive starts on a topic frame.
inline bool receiveTopicAndPayload(zmq::socket_t& socket, std::string& topic,
                                   zmq::message_t& payload) {
  zmq::message_t topic_frame;
  try {
    if (!socket.recv(topic_frame).has_value()) {
      return false;
    }
  } catch (const zmq::error_t& error) {
    if (error.num() == EINTR) {
      return false;
    }
    throw;
  }

  bool well_formed = topic_frame.more();
  if (well_formed) {
    (void)socket.recv(payload);
    well_formed = !payload.more();
  }

  zmq::message_t extra;
  while (socket.get(zmq::sockopt::rcvmore)) {
    (void)socket.recv(extra);
  }

  topic.assign(static_cast<const char*>(topic_frame.data()),
               topic_frame.size());
  return well_formed;
}

#endif
