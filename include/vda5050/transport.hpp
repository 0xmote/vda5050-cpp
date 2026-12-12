// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// Minimal MQTT abstraction used by vda5050::Vehicle. The library ships an
// Eclipse Paho implementation (vda5050/paho_transport.hpp); tests use an
// in-memory fake. A ROS 2 or other middleware bridge can implement this too.
#pragma once

#include <functional>
#include <string>

namespace vda5050 {

struct LastWill {
  std::string topic;
  std::string payload;
  int qos = 1;
  bool retained = true;
};

class MqttTransport {
 public:
  using MessageHandler = std::function<void(const std::string& topic, const std::string& payload)>;
  using ConnectedHandler = std::function<void()>;

  virtual ~MqttTransport() = default;

  /// Called for every received message (from the transport's own thread).
  virtual void set_message_handler(MessageHandler handler) = 0;
  /// Called after every successful (re)connection, after subscriptions are restored.
  virtual void set_connected_handler(ConnectedHandler handler) = 0;

  /// Connect with the given last will. Blocks until connected; throws on failure.
  virtual void connect(const LastWill& will) = 0;
  /// Subscribe; the transport restores the subscription after a reconnect.
  virtual void subscribe(const std::string& topic, int qos) = 0;
  /// Publish. Must be safe to call from any thread. Must not throw when offline
  /// (QoS 0 messages may be dropped).
  virtual void publish(const std::string& topic, const std::string& payload, int qos,
                       bool retained) = 0;
  /// Graceful disconnect (the broker does not send the last will).
  virtual void disconnect() = 0;
};

}  // namespace vda5050
