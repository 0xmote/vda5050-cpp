// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
#include "vda5050/paho_transport.hpp"

#include <mqtt/async_client.h>

#include <iostream>
#include <mutex>
#include <stdexcept>
#include <utility>
#include <vector>

namespace vda5050 {

struct PahoTransport::Impl {
  PahoTransportOptions options;
  std::unique_ptr<mqtt::async_client> client;
  std::mutex mutex;
  std::vector<std::pair<std::string, int>> subscriptions;
  MessageHandler on_message;
  ConnectedHandler on_connected;

  void resubscribe() {
    std::vector<std::pair<std::string, int>> subs;
    {
      std::lock_guard<std::mutex> lock(mutex);
      subs = subscriptions;
    }
    for (const auto& [topic, qos] : subs) {
      try {
        client->subscribe(topic, qos);
      } catch (const mqtt::exception& e) {
        std::cerr << "[vda5050] resubscribe " << topic << " failed: " << e.what() << "\n";
      }
    }
  }
};

PahoTransport::PahoTransport(PahoTransportOptions options) : impl_(std::make_unique<Impl>()) {
  impl_->options = std::move(options);
  if (impl_->options.clientId.empty()) {
    throw std::invalid_argument("PahoTransportOptions.clientId must not be empty");
  }
  impl_->client =
      std::make_unique<mqtt::async_client>(impl_->options.serverUri, impl_->options.clientId);
  Impl* impl = impl_.get();
  impl_->client->set_message_callback([impl](mqtt::const_message_ptr msg) {
    MessageHandler handler;
    {
      std::lock_guard<std::mutex> lock(impl->mutex);
      handler = impl->on_message;
    }
    if (handler) handler(msg->get_topic(), msg->to_string());
  });
  impl_->client->set_connected_handler([impl](const std::string& /*cause*/) {
    // Restore subscriptions on automatic reconnect (clean session).
    impl->resubscribe();
    ConnectedHandler handler;
    {
      std::lock_guard<std::mutex> lock(impl->mutex);
      handler = impl->on_connected;
    }
    if (handler) handler();
  });
}

PahoTransport::~PahoTransport() {
  try {
    if (impl_->client && impl_->client->is_connected()) impl_->client->disconnect()->wait();
  } catch (...) {
  }
}

void PahoTransport::set_message_handler(MessageHandler handler) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->on_message = std::move(handler);
}

void PahoTransport::set_connected_handler(ConnectedHandler handler) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->on_connected = std::move(handler);
}

void PahoTransport::connect(const LastWill& will) {
  const auto& o = impl_->options;
  auto builder = mqtt::connect_options_builder()
                     .mqtt_version(MQTTVERSION_3_1_1)
                     .keep_alive_interval(o.keepAlive)
                     .clean_session(o.cleanSession)
                     .connect_timeout(o.connectTimeout)
                     .automatic_reconnect(o.minReconnectDelay, o.maxReconnectDelay)
                     .will(mqtt::message(will.topic, will.payload, will.qos, will.retained));
  if (o.username) builder.user_name(*o.username);
  if (o.password) builder.password(*o.password);
  const bool tls = o.serverUri.rfind("ssl://", 0) == 0 || o.serverUri.rfind("mqtts://", 0) == 0;
  if (tls) {
    mqtt::ssl_options ssl;
    if (o.trustStore) ssl.set_trust_store(*o.trustStore);
    if (o.keyStore) ssl.set_key_store(*o.keyStore);
    if (o.privateKey) ssl.set_private_key(*o.privateKey);
    ssl.set_enable_server_cert_auth(o.verifyServer);
    ssl.set_verify(o.verifyServer);
    builder.ssl(std::move(ssl));
  }
  impl_->client->connect(builder.finalize())->wait();
}

void PahoTransport::subscribe(const std::string& topic, int qos) {
  {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->subscriptions.emplace_back(topic, qos);
  }
  impl_->client->subscribe(topic, qos)->wait();
}

void PahoTransport::publish(const std::string& topic, const std::string& payload, int qos,
                            bool retained) {
  try {
    impl_->client->publish(mqtt::make_message(topic, payload, qos, retained));
  } catch (const mqtt::exception& e) {
    // Offline or buffer full: QoS 0 messages are best effort by definition.
    std::cerr << "[vda5050] publish " << topic << " failed: " << e.what() << "\n";
  }
}

void PahoTransport::disconnect() {
  try {
    if (impl_->client->is_connected()) impl_->client->disconnect()->wait();
  } catch (const mqtt::exception& e) {
    std::cerr << "[vda5050] disconnect failed: " << e.what() << "\n";
  }
}

}  // namespace vda5050
