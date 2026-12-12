// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// In-memory fakes for unit tests: no broker, no threads (Threading::External).
#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "vda5050/vda5050.hpp"

namespace vda5050::test {

struct Published {
  std::string topic;
  std::string payload;
  int qos;
  bool retained;
};

class FakeTransport : public MqttTransport {
 public:
  void set_message_handler(MessageHandler h) override { on_message_ = std::move(h); }
  void set_connected_handler(ConnectedHandler h) override { on_connected_ = std::move(h); }
  void connect(const LastWill& will) override {
    will_ = will;
    connected_ = true;
    if (on_connected_) on_connected_();
  }
  void subscribe(const std::string& topic, int qos) override {
    subscriptions.emplace_back(topic, qos);
  }
  void publish(const std::string& topic, const std::string& payload, int qos,
               bool retained) override {
    std::lock_guard<std::mutex> l(m_);
    published.push_back({topic, payload, qos, retained});
  }
  void disconnect() override { connected_ = false; }

  void deliver(const std::string& topic, const std::string& payload) { on_message_(topic, payload); }

  std::vector<Published> on_topic(const std::string& suffix) {
    std::lock_guard<std::mutex> l(m_);
    std::vector<Published> out;
    for (const auto& p : published) {
      if (p.topic.size() >= suffix.size() &&
          p.topic.compare(p.topic.size() - suffix.size(), suffix.size(), suffix) == 0)
        out.push_back(p);
    }
    return out;
  }

  LastWill will_;
  bool connected_ = false;
  std::vector<std::pair<std::string, int>> subscriptions;
  std::vector<Published> published;

 private:
  std::mutex m_;
  MessageHandler on_message_;
  ConnectedHandler on_connected_;
};

class FakeDriver : public NavigationDriver {
 public:
  void navigate(const NavigationGoal& g) override { goals.push_back(g); }
  void pause() override { ++pauses; }
  void resume() override { ++resumes; }
  void cancel() override { ++cancels; }
  std::optional<bool> is_start_node_reachable(const Node& n) override {
    if (start_reachable) return *start_reachable;
    (void)n;
    return std::nullopt;
  }
  bool can_reach_all_nodes(const Order&) override { return route_ok; }
  bool can_reach_orientation(const Edge&) override { return orientation_ok; }

  std::vector<NavigationGoal> goals;
  int pauses = 0, resumes = 0, cancels = 0;
  std::optional<bool> start_reachable = true;
  bool route_ok = true;
  bool orientation_ok = true;
};

class FakeStatus : public StatusProvider {
 public:
  RobotStatus status() override {
    std::lock_guard<std::mutex> l(m_);
    return s_;
  }
  void set(const RobotStatus& s) {
    std::lock_guard<std::mutex> l(m_);
    s_ = s;
  }
  void set_mode(OperatingMode m) {
    std::lock_guard<std::mutex> l(m_);
    s_.operatingMode = m;
  }
  FakeStatus() {
    s_.position = MobileRobotPosition{0.0, 0.0, 0.0, "map1", true, std::nullopt, std::nullopt};
    s_.powerSupply.stateOfCharge = 90.0;
  }

 private:
  std::mutex m_;
  RobotStatus s_;
};

}  // namespace vda5050::test
