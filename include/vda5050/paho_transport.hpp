// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include "vda5050/transport.hpp"

namespace vda5050 {

struct PahoTransportOptions {
  std::string serverUri = "tcp://localhost:1883";  ///< "ssl://host:8883" for TLS
  std::string clientId;                              ///< default: manufacturer_serialNumber
  std::chrono::seconds keepAlive{10};
  bool cleanSession = true;
  std::optional<std::string> username;
  std::optional<std::string> password;
  // TLS (used when serverUri starts with ssl:// or mqtts://)
  std::optional<std::string> trustStore;   ///< CA certificate file (PEM)
  std::optional<std::string> keyStore;     ///< client certificate (PEM)
  std::optional<std::string> privateKey;   ///< client private key (PEM)
  bool verifyServer = true;
  std::chrono::seconds connectTimeout{10};
  std::chrono::seconds minReconnectDelay{1};
  std::chrono::seconds maxReconnectDelay{30};
};

/// MqttTransport implemented with Eclipse Paho MQTT C++ (MQTT 3.1.1).
class PahoTransport : public MqttTransport {
 public:
  explicit PahoTransport(PahoTransportOptions options);
  ~PahoTransport() override;

  void set_message_handler(MessageHandler handler) override;
  void set_connected_handler(ConnectedHandler handler) override;
  void connect(const LastWill& will) override;
  void subscribe(const std::string& topic, int qos) override;
  void publish(const std::string& topic, const std::string& payload, int qos,
               bool retained) override;
  void disconnect() override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace vda5050
