// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
#include "vda5050/vehicle.hpp"

#include <algorithm>
#include <stdexcept>

#include "vda5050/timestamp.hpp"
#include "vehicle_core.hpp"

namespace vda5050 {

// ============================================================================
// ActionReporter
// ============================================================================

void ActionReporter::report(ActionStatus status, std::optional<std::string> result) const {
  if (auto core = core_.lock()) {
    std::weak_ptr<detail::VehicleCore> weak = core;
    std::string id = action_id_;
    core->post([weak, id, status, result]() {
      if (auto c = weak.lock()) c->on_action_report(id, status, result);
    });
  }
}

namespace detail {

// ============================================================================
// construction, loop
// ============================================================================

VehicleCore::VehicleCore(VehicleConfig config, std::shared_ptr<MqttTransport> transport,
                         std::shared_ptr<NavigationDriver> driver,
                         std::shared_ptr<StatusProvider> status)
    : config_(std::move(config)),
      transport_(std::move(transport)),
      driver_(std::move(driver)),
      status_provider_(std::move(status)) {
  if (!transport_ || !driver_ || !status_provider_) {
    throw std::invalid_argument("Vehicle: transport, driver and status provider are required");
  }
  if (!is_valid_topic_level(config_.manufacturer) || !is_valid_topic_level(config_.interfaceName)) {
    throw std::invalid_argument("Vehicle: invalid manufacturer/interfaceName topic level");
  }
  if (!is_valid_serial_number(config_.serialNumber)) {
    throw std::invalid_argument(
        "Vehicle: serialNumber may only contain A-Z a-z 0-9 _ . : - (section 4.2)");
  }
  if (config_.stateInterval > std::chrono::seconds(30)) {
    throw std::invalid_argument("Vehicle: stateInterval must be <= 30 s (section 6.6)");
  }
  topics_.interfaceName = config_.interfaceName;
  topics_.manufacturer = config_.manufacturer;
  topics_.serialNumber = config_.serialNumber;
}

VehicleCore::~VehicleCore() {
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    stopping_ = true;
  }
  queue_cv_.notify_all();
  if (worker_.joinable() && worker_.get_id() != std::this_thread::get_id()) worker_.join();
  if (worker_.joinable()) worker_.detach();
}

void VehicleCore::post(std::function<void()> fn) {
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    queue_.push_back(std::move(fn));
  }
  queue_cv_.notify_one();
}

void VehicleCore::log(const std::string& text) const {
  if (config_.logger) config_.logger(text);
}

void VehicleCore::register_action(ActionDefinition def) {
  if (started_) throw std::logic_error("register_action() must be called before start()");
  if (def.actionType.empty() || !def.on_start) {
    throw std::invalid_argument("ActionDefinition needs actionType and on_start");
  }
  if (builtin_known(def.actionType, ActionScope::Instant) ||
      builtin_known(def.actionType, ActionScope::Node)) {
    throw std::invalid_argument("action '" + def.actionType + "' is built into vda5050::Vehicle");
  }
  actions_[def.actionType] = std::move(def);
}

void VehicleCore::start() {
  if (started_) return;
  started_ = true;
  {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    factsheet_cache_ = build_factsheet();
  }
  std::weak_ptr<VehicleCore> weak = weak_from_this();
  transport_->set_message_handler([weak](const std::string& topic, const std::string& payload) {
    if (auto c = weak.lock()) c->post([weak, topic, payload]() {
        if (auto c2 = weak.lock()) c2->on_message(topic, payload);
      });
  });
  transport_->set_connected_handler([weak]() {
    if (auto c = weak.lock()) c->post([weak]() {
        if (auto c2 = weak.lock()) c2->on_connected();
      });
  });

  // Section 6.5: last will CONNECTION_BROKEN on the connection topic, retained, QoS 1.
  Connection will;
  will.header = make_header(topic::kConnection);
  will.connectionState = ConnectionState::ConnectionBroken;
  transport_->connect(LastWill{topics_.topic(topic::kConnection), serialize(will), 1, true});

  // Section 4.1: QoS 0 for order, instantActions, zoneSet, responses.
  transport_->subscribe(topics_.topic(topic::kOrder), 0);
  transport_->subscribe(topics_.topic(topic::kInstantActions), 0);
  transport_->subscribe(topics_.topic(topic::kResponses), 0);
  if (zones_supported()) transport_->subscribe(topics_.topic(topic::kZoneSet), 0);

  const auto now = SteadyClock::now();
  next_periodic_ = now;
  next_poll_ = now;
  next_vis_ = now;
  // ONLINE + factsheet + first state are published by on_connected().
  if (config_.threading == Threading::Internal) {
    worker_ = std::thread([this]() { run(); });
  }
}

void VehicleCore::stop() {
  if (!started_) return;
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    stopping_ = true;
  }
  queue_cv_.notify_all();
  if (worker_.joinable()) worker_.join();
  // Worker stopped: safe to publish from this thread. Section 6.5: OFFLINE, then disconnect.
  publish_connection(ConnectionState::Offline);
  transport_->disconnect();
  started_ = false;
}

void VehicleCore::run() {
  for (;;) {
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      if (stopping_) return;
    }
    process_batch(true);
  }
}

void VehicleCore::spin_some() {
  if (config_.threading != Threading::External) {
    throw std::logic_error("spin_some() requires Threading::External");
  }
  process_batch(false);
}

void VehicleCore::process_batch(bool block) {
  std::deque<std::function<void()>> batch;
  {
    std::unique_lock<std::mutex> lock(queue_mutex_);
    if (block && queue_.empty()) {
      queue_cv_.wait_until(lock, next_deadline(), [this]() { return !queue_.empty() || stopping_; });
    }
    if (stopping_) return;
    batch.swap(queue_);
  }
  for (auto& fn : batch) {
    try {
      fn();
    } catch (const std::exception& e) {
      log(std::string("event handler threw: ") + e.what());
    }
  }
  tick();
}

SteadyClock::time_point VehicleCore::next_deadline() const {
  auto d = std::min(next_periodic_, next_poll_);
  if (config_.visualizationInterval.count() > 0) d = std::min(d, next_vis_);
  if (dirty_ || force_publish_) d = std::min(d, last_state_pub_ + config_.minimumStateInterval);
  for (const auto& e : errors_) {
    if (e.scope == ErrorScope::Timed) d = std::min(d, e.expires);
  }
  if (!requests_.empty()) d = std::min(d, SteadyClock::now() + std::chrono::milliseconds(100));
  return d;
}

void VehicleCore::tick() {
  const auto now = SteadyClock::now();
  if (now >= next_poll_) {
    poll_status(true);
    next_poll_ = now + config_.statusPollInterval;
  }
  check_leases();
  // Timed errors (DUPLICATE_ZONE_SET).
  const auto before = errors_.size();
  errors_.erase(std::remove_if(errors_.begin(), errors_.end(),
                               [now](const TrackedError& e) {
                                 return e.scope == ErrorScope::Timed && now >= e.expires;
                               }),
                errors_.end());
  if (errors_.size() != before) dirty_ = true;

  if (!hibernating_) {
    const bool periodic_due = now >= next_periodic_;
    const bool event_due = (dirty_ || force_publish_) &&
                           (force_publish_ || now >= last_state_pub_ + config_.minimumStateInterval);
    if (periodic_due || event_due) publish_state();
    if (config_.visualizationInterval.count() > 0 && now >= next_vis_) {
      publish_visualization();
      next_vis_ = now + config_.visualizationInterval;
    }
  }
  // Keep the snapshot fresh even when publishing is throttled.
  if (dirty_) {
    State s = build_state(last_status_);
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    s.header = snapshot_.header;
    snapshot_ = std::move(s);
  }
}

// ============================================================================
// publishing
// ============================================================================

Header VehicleCore::make_header(std::string_view topic_name) {
  Header h;
  h.headerId = header_ids_[std::string(topic_name)]++;
  h.timestamp = now_timestamp();
  h.version = config_.protocolVersion;
  h.manufacturer = config_.manufacturer;
  h.serialNumber = config_.serialNumber;
  return h;
}

void VehicleCore::poll_status(bool event_check) {
  try {
    last_status_ = status_provider_->status();
    have_status_ = true;
  } catch (const std::exception& e) {
    log(std::string("StatusProvider::status() threw: ") + e.what());
    return;
  }
  const OperatingMode mode = last_status_.operatingMode;
  if (last_mode_ && *last_mode_ != mode) {
    log("operating mode " + std::string(to_string(*last_mode_)) + " -> " +
        std::string(to_string(mode)));
    // Table 11: clear order when entering MANUAL, STARTUP, SERVICE, TEACH_IN.
    if (mode == OperatingMode::Manual || mode == OperatingMode::Startup ||
        mode == OperatingMode::Service || mode == OperatingMode::TeachIn) {
      clear_order("operating mode " + std::string(to_string(mode)));
      if (mode != OperatingMode::Manual) last_node_id_.clear();  // table 11
    }
    // Table 11: clear zone requests when entering anything but AUTOMATIC/SEMIAUTOMATIC.
    if (mode != OperatingMode::Automatic && mode != OperatingMode::Semiautomatic) {
      remove_all_requests(true, "operating mode " + std::string(to_string(mode)));
    }
    if (mode_accepts_orders()) clear_errors(ErrorScope::UntilModeAllowsOrders);
    dirty_ = true;
    advance();
  }
  last_mode_ = mode;
  if (!event_check) return;
  // Section 6.6: fields whose change triggers a state message.
  Json fields;
  fields["operatingMode"] = mode;
  fields["driving"] = last_status_.driving.value_or(navigating_ && !paused_ && !hw_paused_);
  fields["charging"] = last_status_.powerSupply.charging;
  fields["safety"] = last_status_.safetyState;
  fields["loads"] = last_status_.loads ? to_json_value(*last_status_.loads) : Json();
  fields["maps"] = last_status_.maps ? to_json_value(*last_status_.maps) : Json();
  if (fields != last_event_fields_) {
    if (!last_event_fields_.is_null()) dirty_ = true;
    last_event_fields_ = std::move(fields);
  }
}

State VehicleCore::build_state(const RobotStatus& st) const {
  State s;
  s.maps = st.maps;
  if (zones_supported()) {
    std::vector<ZoneSetInfo> infos;
    for (const auto& [id, zs] : zone_sets_) {
      infos.push_back(ZoneSetInfo{id, zs.first.mapId, zs.second});
    }
    s.zoneSets = std::move(infos);
  }
  s.orderId = order_id_;
  s.orderUpdateId = order_update_id_;
  s.lastNodeId = last_node_id_;
  s.lastNodeSequenceId = last_node_seq_;
  for (const auto& n : nodes_) {
    NodeState ns;
    ns.nodeId = n.nodeId;
    ns.sequenceId = n.sequenceId;
    ns.nodeDescriptor = n.nodeDescriptor;
    ns.released = n.released;
    if (n.nodePosition) {
      ns.nodePosition = NodeStatePosition{n.nodePosition->x, n.nodePosition->y,
                                          n.nodePosition->theta, n.nodePosition->mapId};
    }
    s.nodeStates.push_back(std::move(ns));
  }
  for (const auto& e : edges_) {
    EdgeState es;
    es.edgeId = e.edgeId;
    es.sequenceId = e.sequenceId;
    es.edgeDescriptor = e.edgeDescriptor;
    es.released = e.released;
    es.trajectory = e.trajectory;
    s.edgeStates.push_back(std::move(es));
  }
  s.plannedPath = st.plannedPath;
  s.intermediatePath = st.intermediatePath;
  s.mobileRobotPosition = st.position;
  s.velocity = st.velocity;
  s.loads = st.loads;
  s.driving = st.driving.value_or(navigating_ && !paused_ && !hw_paused_);
  s.paused = paused_ || hw_paused_;
  s.newBaseRequest = new_base_request_;
  if (zones_supported()) {
    std::vector<ZoneRequest> zr;
    for (const auto& r : requests_) {
      if (r.is_zone) zr.push_back(r.zone);
    }
    s.zoneRequests = std::move(zr);
  }
  std::vector<EdgeRequest> er;
  for (const auto& r : requests_) {
    if (!r.is_zone) er.push_back(r.edge);
  }
  s.edgeRequests = std::move(er);
  s.distanceSinceLastNode = st.distanceSinceLastNode;
  for (const auto& a : order_actions_) s.actionStates.push_back(a.state);
  for (const auto& a : instant_actions_) s.instantActionStates.push_back(a.state);
  if (zones_supported() || !zone_actions_.empty()) {
    std::vector<ActionState> za;
    for (const auto& a : zone_actions_) za.push_back(a.state);
    s.zoneActionStates = std::move(za);
  }
  s.powerSupply = st.powerSupply;
  s.operatingMode = st.operatingMode;
  for (const auto& e : errors_) s.errors.push_back(e.error);
  if (!st.information.empty()) s.information = st.information;
  s.safetyState = st.safetyState;
  return s;
}

void VehicleCore::publish_state() {
  poll_status(false);
  State s = build_state(last_status_);
  s.header = make_header(topic::kState);
  last_state_header_id_ = s.header.headerId;
  transport_->publish(topics_.topic(topic::kState), serialize(s), 0, false);
  const auto now = SteadyClock::now();
  last_state_pub_ = now;
  next_periodic_ = now + config_.stateInterval;
  dirty_ = false;
  force_publish_ = false;
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  snapshot_ = std::move(s);
}

void VehicleCore::publish_connection(ConnectionState state) {
  Connection c;
  c.header = make_header(topic::kConnection);
  c.connectionState = state;
  // Section 6.5: retained, QoS 1 (section 4.1).
  transport_->publish(topics_.topic(topic::kConnection), serialize(c), 1, true);
}

void VehicleCore::publish_factsheet() {
  Factsheet f = build_factsheet();
  f.header = make_header(topic::kFactsheet);
  // Section 6.10: retained. Section 4.1: QoS 0.
  transport_->publish(topics_.topic(topic::kFactsheet), serialize(f), 0, true);
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  factsheet_cache_ = std::move(f);
}

void VehicleCore::publish_visualization() {
  Visualization v;
  v.header = make_header(topic::kVisualization);
  v.referenceStateHeaderId = last_state_header_id_;
  v.mobileRobotPosition = last_status_.position;
  v.velocity = last_status_.velocity;
  v.plannedPath = last_status_.plannedPath;
  v.intermediatePath = last_status_.intermediatePath;
  transport_->publish(topics_.topic(topic::kVisualization), serialize(v), 0, false);
}

void VehicleCore::on_connected() {
  log("connected to broker");
  publish_connection(hibernating_ ? ConnectionState::Hibernating : ConnectionState::Online);
  publish_factsheet();
  force_publish_ = true;
}

void VehicleCore::on_message(const std::string& topic_name, const std::string& payload) {
  const std::string prefix = topics_.prefix();
  if (topic_name.rfind(prefix, 0) != 0) return;
  const std::string name = topic_name.substr(prefix.size());
  if (name == topic::kOrder) {
    if (hibernating_) {
      log("order ignored while HIBERNATING");
      return;
    }
    handle_order(payload);
  } else if (name == topic::kInstantActions) {
    handle_instant_actions(payload);
  } else if (name == topic::kZoneSet) {
    if (!hibernating_) handle_zone_set(payload);
  } else if (name == topic::kResponses) {
    if (!hibernating_) handle_responses(payload);
  }
}

Factsheet VehicleCore::build_factsheet() const {
  Factsheet f = config_.factsheet;
  f.protocolFeatures.optionalParameters = config_.optionalParameters;
  auto& list = f.protocolFeatures.mobileRobotActions;
  auto add = [&list](MobileRobotAction a) {
    for (const auto& existing : list) {
      if (existing.actionType == a.actionType) return;
    }
    list.push_back(std::move(a));
  };
  auto builtin = [](std::string type, std::string desc, std::vector<ActionScope> scopes,
                    std::vector<ActionParameterDefinition> params = {}) {
    MobileRobotAction a;
    a.actionType = std::move(type);
    a.actionDescription = std::move(desc);
    a.actionScopes = std::move(scopes);
    if (!params.empty()) a.actionParameters = std::move(params);
    a.pauseAllowed = false;
    a.cancelAllowed = false;
    return a;
  };
  using S = ActionScope;
  auto p = [](std::string key, ValueDataType t, bool optional) {
    ActionParameterDefinition d;
    d.key = std::move(key);
    d.valueDataType = t;
    d.isOptional = optional;
    return d;
  };
  add(builtin("cancelOrder", "Cancel the active order", {S::Instant},
              {p("orderId", ValueDataType::String, true)}));
  add(builtin("startPause", "Activate pause mode", {S::Instant}));
  add(builtin("stopPause", "Deactivate pause mode", {S::Instant}));
  add(builtin("stateRequest", "Publish a state message", {S::Instant}));
  add(builtin("factsheetRequest", "Publish the factsheet", {S::Instant}));
  add(builtin("clearInstantActions", "Remove finished/failed instant action states", {S::Instant}));
  add(builtin("trigger", "Release waitForTrigger actions waiting for FLEET_CONTROL", {S::Instant}));
  add(builtin("retry", "Retry a RETRIABLE action", {S::Instant},
              {p("actionId", ValueDataType::String, false)}));
  add(builtin("skipRetry", "Set a RETRIABLE action to FAILED", {S::Instant},
              {p("actionId", ValueDataType::String, false)}));
  {
    std::vector<ActionScope> scopes{S::Node};
    if (zones_supported()) scopes.push_back(S::Zone);
    MobileRobotAction w = builtin("waitForTrigger", "Wait for a trigger", scopes,
                                  {p("triggerType", ValueDataType::Array, false)});
    w.pauseAllowed = true;
    w.cancelAllowed = true;
    add(std::move(w));
  }
  if (zones_supported()) {
    add(builtin("clearZoneActions", "Remove finished/failed zone action states", {S::Instant}));
    add(builtin("enableZoneSet", "Enable a stored zone set", {S::Instant},
                {p("zoneSetId", ValueDataType::String, false)}));
    add(builtin("deleteZoneSet", "Delete a stored zone set", {S::Instant},
                {p("zoneSetId", ValueDataType::String, false)}));
  }
  if (config_.enableHibernation) {
    add(builtin("startHibernation", "Enter hibernate mode", {S::Instant},
                {p("wakeUpTime", ValueDataType::String, true)}));
    add(builtin("stopHibernation", "Leave hibernate mode", {S::Instant}));
  }
  for (const auto& [type, def] : actions_) {
    MobileRobotAction a;
    a.actionType = type;
    if (!def.description.empty()) a.actionDescription = def.description;
    a.actionScopes = def.scopes;
    if (!def.parameters.empty()) a.actionParameters = def.parameters;
    a.actionResult = def.resultDescription;
    if (!def.blockingTypes.empty()) a.blockingTypes = def.blockingTypes;
    a.pauseAllowed = def.pauseAllowed;
    a.cancelAllowed = def.cancelAllowed;
    add(std::move(a));
  }
  auto& t = f.protocolLimits.timing;
  t.minimumStateInterval = std::chrono::duration<double>(config_.minimumStateInterval).count();
  t.defaultStateInterval = std::chrono::duration<double>(config_.stateInterval).count();
  if (config_.visualizationInterval.count() > 0) {
    t.visualizationInterval = std::chrono::duration<double>(config_.visualizationInterval).count();
  }
  return f;
}

// ============================================================================
// errors
// ============================================================================

void VehicleCore::add_error(Error e, ErrorScope scope, std::string key,
                            std::chrono::milliseconds ttl) {
  for (auto& existing : errors_) {
    const bool same_key = !key.empty() && existing.key == key;
    const bool same_error = key.empty() && existing.scope == scope &&
                            json_equal(existing.error, e);
    if (same_key || same_error) {
      existing.error = std::move(e);
      existing.expires = SteadyClock::now() + ttl;
      dirty_ = true;
      return;
    }
  }
  log("error " + e.errorType + " (" + std::string(to_string(e.errorLevel)) + ")" +
      (e.errorDescription ? ": " + *e.errorDescription : std::string()));
  errors_.push_back(TrackedError{std::move(e), scope, std::move(key), SteadyClock::now() + ttl});
  dirty_ = true;
}

void VehicleCore::clear_errors(ErrorScope scope) {
  const auto before = errors_.size();
  errors_.erase(std::remove_if(errors_.begin(), errors_.end(),
                               [scope](const TrackedError& e) { return e.scope == scope; }),
                errors_.end());
  if (errors_.size() != before) dirty_ = true;
}

void VehicleCore::clear_error_key(const std::string& key) {
  const auto before = errors_.size();
  errors_.erase(std::remove_if(errors_.begin(), errors_.end(),
                               [&key](const TrackedError& e) { return e.key == key; }),
                errors_.end());
  if (errors_.size() != before) dirty_ = true;
}

bool VehicleCore::has_blocking_error() const {
  // Section 6.6.5.1: CRITICAL and FATAL -> the robot shall not continue driving.
  return std::any_of(errors_.begin(), errors_.end(), [](const TrackedError& e) {
    return e.error.errorLevel == ErrorLevel::Critical || e.error.errorLevel == ErrorLevel::Fatal;
  });
}

void VehicleCore::on_set_error(Error error) {
  const std::string key = "robot:" + error.errorType;
  add_error(std::move(error), ErrorScope::Robot, key);
}

void VehicleCore::on_clear_error(const std::string& type) {
  clear_error_key("robot:" + type);
  advance();
}

// ============================================================================
// snapshots
// ============================================================================

State VehicleCore::snapshot() const {
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  return snapshot_;
}

Factsheet VehicleCore::factsheet_snapshot() const {
  std::lock_guard<std::mutex> lock(snapshot_mutex_);
  return factsheet_cache_;
}

std::string VehicleCore::next_request_id() {
  std::lock_guard<std::mutex> lock(request_counter_mutex_);
  return "req-" + std::to_string(++request_counter_);
}

}  // namespace detail

// ============================================================================
// Vehicle facade
// ============================================================================

using detail::VehicleCore;

Vehicle::Vehicle(VehicleConfig config, std::shared_ptr<MqttTransport> transport,
                 std::shared_ptr<NavigationDriver> driver, std::shared_ptr<StatusProvider> status)
    : core_(std::make_shared<VehicleCore>(std::move(config), std::move(transport),
                                          std::move(driver), std::move(status))) {}

Vehicle::~Vehicle() {
  try {
    core_->stop();
  } catch (...) {
  }
}

void Vehicle::register_action(ActionDefinition definition) {
  core_->register_action(std::move(definition));
}
void Vehicle::set_request_callback(std::function<void(const RequestUpdate&)> callback) {
  core_->request_callback = std::move(callback);
}
void Vehicle::set_zone_sets_callback(
    std::function<void(const std::vector<std::pair<ZoneSet, ZoneSetStatus>>&)> callback) {
  core_->zone_sets_callback = std::move(callback);
}
void Vehicle::start() { core_->start(); }
void Vehicle::stop() { core_->stop(); }
void Vehicle::spin_some() { core_->spin_some(); }

#define VDA5050_POST(expr)                         \
  std::weak_ptr<VehicleCore> weak = core_;         \
  core_->post([=]() {                              \
    if (auto c = weak.lock()) c->expr;             \
  })

void Vehicle::node_reached(std::uint32_t sequenceId) { VDA5050_POST(on_node_reached(sequenceId)); }
void Vehicle::navigation_failed(std::uint32_t sequenceId, std::string reason) {
  VDA5050_POST(on_navigation_failed(sequenceId, reason));
}
void Vehicle::navigation_stopped() { VDA5050_POST(on_navigation_stopped()); }
void Vehicle::set_hardware_paused(bool paused) { VDA5050_POST(on_hardware_paused(paused)); }
void Vehicle::status_changed() { VDA5050_POST(mark_dirty()); }
void Vehicle::set_new_base_request(bool request) { VDA5050_POST(on_new_base_request(request)); }
void Vehicle::set_error(Error error) { VDA5050_POST(on_set_error(error)); }
void Vehicle::clear_error(const std::string& errorType) { VDA5050_POST(on_clear_error(errorType)); }
void Vehicle::local_trigger(const std::string& type) { VDA5050_POST(on_local_trigger(type)); }
void Vehicle::request_in_use(const std::string& requestId) {
  VDA5050_POST(on_request_in_use(requestId));
}
void Vehicle::release_request(const std::string& requestId) {
  VDA5050_POST(on_release_request(requestId));
}
void Vehicle::execute_zone_actions(const std::string& zoneSetId, const std::string& zoneId,
                                   ZoneActionPhase phase) {
  VDA5050_POST(on_execute_zone_actions(zoneSetId, zoneId, phase));
}
void Vehicle::publish_state_now() { VDA5050_POST(force_publish()); }

std::string Vehicle::request_zone_access(const std::string& zoneSetId, const std::string& zoneId) {
  const std::string id = core_->next_request_id();
  VDA5050_POST(on_request_zone(id, zoneSetId, zoneId, std::nullopt));
  return id;
}
std::string Vehicle::request_zone_replanning(const std::string& zoneSetId,
                                             const std::string& zoneId, Trajectory trajectory) {
  const std::string id = core_->next_request_id();
  VDA5050_POST(on_request_zone(id, zoneSetId, zoneId, trajectory));
  return id;
}
std::string Vehicle::request_corridor(const std::string& edgeId, std::uint32_t sequenceId) {
  const std::string id = core_->next_request_id();
  VDA5050_POST(on_request_corridor(id, edgeId, sequenceId));
  return id;
}

#undef VDA5050_POST

State Vehicle::state_snapshot() const { return core_->snapshot(); }
Factsheet Vehicle::factsheet() const { return core_->factsheet_snapshot(); }
const TopicLayout& Vehicle::topics() const { return core_->topics(); }

}  // namespace vda5050
