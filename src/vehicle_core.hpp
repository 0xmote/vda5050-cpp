// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// Internal: the protocol engine behind vda5050::Vehicle. Everything except
// post(), the snapshot accessors and the constructor runs on the worker thread.
#pragma once

#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "vda5050/json.hpp"
#include "vda5050/vehicle.hpp"

namespace vda5050::detail {

using SteadyClock = std::chrono::steady_clock;

struct TrackedAction {
  Action action;
  ActionScope scope = ActionScope::Node;
  std::optional<std::uint32_t> sequenceId;  // order actions: node or edge sequenceId
  std::optional<std::string> zoneSetId;
  std::optional<std::string> zoneId;
  ActionState state;
  const ActionDefinition* def = nullptr;  // nullptr for built-ins
  bool builtin_wait_for_trigger = false;
  bool started = false;
  std::optional<ActionStatus> status_before_pause;

  bool pause_allowed() const { return def ? def->pauseAllowed : builtin_wait_for_trigger; }
  bool cancel_allowed() const { return def ? def->cancelAllowed : true; }
};

enum class ErrorScope {
  UntilOrderAccepted,    // order rejection errors (table 9)
  UntilInstantAccepted,  // INVALID_INSTANT_ACTION
  UntilModeAllowsOrders, // MOBILE_ROBOT_NOT_AVAILABLE
  Timed,                 // DUPLICATE_ZONE_SET
  Robot,                 // set_error()/clear_error()
  Internal               // managed by key (request loss, *_STATES_FULL)
};

struct TrackedError {
  Error error;
  ErrorScope scope;
  std::string key;
  SteadyClock::time_point expires{};
};

struct StoredRequest {
  bool is_zone = true;
  ZoneRequest zone;
  EdgeRequest edge;
  std::optional<std::chrono::system_clock::time_point> lease;
  std::optional<std::string> lease_text;
  bool in_use = false;
};

class VehicleCore : public std::enable_shared_from_this<VehicleCore> {
 public:
  VehicleCore(VehicleConfig config, std::shared_ptr<MqttTransport> transport,
              std::shared_ptr<NavigationDriver> driver, std::shared_ptr<StatusProvider> status);
  ~VehicleCore();

  // thread-safe
  void post(std::function<void()> fn);
  State snapshot() const;
  Factsheet factsheet_snapshot() const;

  // lifecycle (caller thread)
  void start();
  void stop();
  void spin_some();

  // setup
  void register_action(ActionDefinition def);
  std::function<void(const RequestUpdate&)> request_callback;
  std::function<void(const std::vector<std::pair<ZoneSet, ZoneSetStatus>>&)> zone_sets_callback;

  // ---- worker-thread API (called via post) ----
  void on_message(const std::string& topic, const std::string& payload);
  void on_connected();
  void on_node_reached(std::uint32_t seq);
  void on_navigation_failed(std::uint32_t seq, const std::string& reason);
  void on_navigation_stopped();
  void on_action_report(const std::string& id, ActionStatus status,
                        std::optional<std::string> result);
  void on_hardware_paused(bool paused);
  void on_set_error(Error error);
  void on_clear_error(const std::string& type);
  void on_local_trigger(const std::string& type);
  void on_new_base_request(bool request);
  void on_request_zone(std::string id, std::string zoneSetId, std::string zoneId,
                       std::optional<Trajectory> trajectory);
  void on_request_corridor(std::string id, std::string edgeId, std::uint32_t seq);
  void on_request_in_use(const std::string& id);
  void on_release_request(const std::string& id);
  void on_execute_zone_actions(const std::string& zoneSetId, const std::string& zoneId,
                               ZoneActionPhase phase);
  void mark_dirty() { dirty_ = true; }
  void force_publish() { force_publish_ = true; }

  std::string next_request_id();
  const TopicLayout& topics() const { return topics_; }
  ActionReporter make_reporter(const std::string& id) {
    return ActionReporter(weak_from_this(), id);
  }

 private:
  // --- loop ---
  void run();
  void process_batch(bool block);
  void tick();
  SteadyClock::time_point next_deadline() const;
  void log(const std::string& text) const;

  // --- publishing ---
  Header make_header(std::string_view topic_name);
  void publish_state();
  void publish_connection(ConnectionState s);
  void publish_factsheet();
  void publish_visualization();
  State build_state(const RobotStatus& status) const;
  Factsheet build_factsheet() const;
  void poll_status(bool force_event_check);

  // --- order (vehicle_order.cpp) ---
  void handle_order(const std::string& payload);
  void reject_order(const std::string& type, ErrorLevel level, std::vector<ErrorReference> refs,
                    const std::string& description,
                    ErrorScope scope = ErrorScope::UntilOrderAccepted);
  std::optional<std::string> validate_structure(const Order& order) const;
  std::optional<std::string> find_unsupported_parameter(const Order& order) const;
  std::optional<std::pair<std::string, std::string>> find_invalid_order_action(
      const Order& order) const;
  bool start_node_reachable(const Node& node);
  void accept_new_order(const Order& order, Json content);
  void accept_order_update(const Order& order, Json content);
  void add_order_action_states(const Node& node);
  void add_order_action_states(const Edge& edge);
  std::pair<std::string, std::uint32_t> decision_point() const;
  bool is_idle() const;
  bool mode_accepts_orders() const;
  bool mode_allows_driving() const;
  void advance();
  void clear_order(const std::string& reason);
  NavigationGoal make_goal(const Edge& edge, const Node& end) const;
  Node last_node_as_node() const;

  // --- actions (vehicle_actions.cpp) ---
  void handle_instant_actions(const std::string& payload);
  bool handle_builtin_instant(TrackedAction& ta, bool& accepted, std::string& reason);
  std::optional<std::string> check_action(const Action& action, ActionScope scope,
                                          const ActionContext& ctx) const;
  std::optional<std::string> check_parameters(const Action& action,
                                              const ActionDefinition& def) const;
  TrackedAction* find_action(const std::string& id);
  void start_action(TrackedAction& ta);
  void process_action_queue();
  bool driving_allowed_by_actions() const;
  void finish_edge_actions(std::uint32_t edge_seq);
  void cancel_running_order_actions(bool fail_noncancelable_waiting);
  void check_cancel_done();
  void pause_actions();
  void resume_actions();
  void set_status(TrackedAction& ta, ActionStatus status,
                  std::optional<std::string> result = std::nullopt);
  ActionContext make_context(const TrackedAction& ta) const;
  void check_states_full();
  bool builtin_known(const std::string& type, ActionScope scope) const;

  // --- zones & requests (vehicle_zones.cpp) ---
  void handle_zone_set(const std::string& payload);
  void handle_responses(const std::string& payload);
  bool zones_supported() const;
  void notify_zone_sets();
  void notify_request(const StoredRequest& r, bool removed, const std::string& reason);
  void lose_release(StoredRequest& r, RequestStatus status);
  void remove_request(const std::string& id, const std::string& reason);
  void remove_all_requests(bool zone_only, const std::string& reason);
  void check_leases();
  std::optional<ZoneReleaseLossBehavior> zone_loss_behavior(const ZoneRequest& r) const;
  const Edge* find_edge(const std::string& edgeId, std::uint32_t seq) const;

  // --- errors ---
  void add_error(Error e, ErrorScope scope, std::string key = {},
                 std::chrono::milliseconds ttl = std::chrono::milliseconds(0));
  void clear_errors(ErrorScope scope);
  void clear_error_key(const std::string& key);
  bool has_blocking_error() const;

  // ---- configuration / collaborators ----
  VehicleConfig config_;
  TopicLayout topics_;
  std::shared_ptr<MqttTransport> transport_;
  std::shared_ptr<NavigationDriver> driver_;
  std::shared_ptr<StatusProvider> status_provider_;
  std::map<std::string, ActionDefinition> actions_;

  // ---- event queue ----
  mutable std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::deque<std::function<void()>> queue_;
  bool stopping_ = false;
  bool started_ = false;
  std::thread worker_;

  // ---- snapshot ----
  mutable std::mutex snapshot_mutex_;
  State snapshot_;
  Factsheet factsheet_cache_;

  // ---- protocol state (worker thread only) ----
  std::map<std::string, std::uint32_t> header_ids_;
  std::string order_id_;
  std::uint32_t order_update_id_ = 0;
  bool order_canceled_ = false;
  Json order_content_;  // last accepted order without header, for SAME_ORDER_UPDATE_ID
  std::string last_node_id_;
  std::uint32_t last_node_seq_ = 0;
  std::optional<Node> last_node_;  // full node data of the last traversed node
  std::deque<Node> nodes_;  // remaining nodes (base + horizon), first = next target
  std::deque<Edge> edges_;  // remaining edges
  std::optional<std::uint32_t> entered_edge_seq_;
  bool navigating_ = false;
  bool stop_pending_ = false;
  std::optional<std::string> cancel_action_id_;

  std::vector<TrackedAction> order_actions_;
  std::vector<TrackedAction> instant_actions_;
  std::vector<TrackedAction> zone_actions_;
  std::deque<std::string> action_queue_;

  bool paused_ = false;
  bool hw_paused_ = false;
  bool new_base_request_ = false;
  bool hibernating_ = false;

  std::vector<TrackedError> errors_;

  std::map<std::string, std::pair<ZoneSet, ZoneSetStatus>> zone_sets_;
  std::vector<StoredRequest> requests_;
  std::uint64_t request_counter_ = 0;
  std::mutex request_counter_mutex_;
  std::uint64_t zone_action_counter_ = 0;

  RobotStatus last_status_;
  bool have_status_ = false;
  std::optional<OperatingMode> last_mode_;
  Json last_event_fields_;

  bool dirty_ = false;
  bool force_publish_ = false;
  SteadyClock::time_point last_state_pub_{};
  SteadyClock::time_point next_periodic_{};
  SteadyClock::time_point next_poll_{};
  SteadyClock::time_point next_vis_{};
  std::uint32_t last_state_header_id_ = 0;
};

}  // namespace vda5050::detail
