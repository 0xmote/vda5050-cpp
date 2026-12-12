// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// Actions: instant actions (6.2.1), blocking types (6.2.2, figure 11),
// predefined actions (6.2.3), action states (6.6.9), cancellation (6.1.3).
#include <algorithm>
#include <cmath>

#include "vehicle_core.hpp"

namespace vda5050::detail {
namespace {

ErrorReference ref(std::string key, std::string value) {
  return ErrorReference{std::move(key), std::move(value)};
}

bool matches_type(const Json& v, ValueDataType t) {
  switch (t) {
    case ValueDataType::Bool:
      return v.is_boolean();
    case ValueDataType::Number:
      return v.is_number();
    case ValueDataType::Integer:
      return v.is_number_integer() ||
             (v.is_number_float() && std::floor(v.get<double>()) == v.get<double>());
    case ValueDataType::String:
      return v.is_string();
    case ValueDataType::Object:
      return v.is_object();
    case ValueDataType::Array:
      return v.is_array();
  }
  return false;
}

const std::string* string_param(const Action& a, const std::string& key) {
  const Json* v = a.parameter(key);
  if (!v || !v->is_string()) return nullptr;
  return &v->get_ref<const std::string&>();
}

bool trigger_types_contain(const Action& a, const std::string& type) {
  const Json* v = a.parameter("triggerType");
  if (!v || !v->is_array()) return false;
  for (const auto& t : *v) {
    if (t.is_string() && t.get<std::string>() == type) return true;
  }
  return false;
}

}  // namespace

// Built-in action types and the scopes they are handled in.
bool VehicleCore::builtin_known(const std::string& type, ActionScope scope) const {
  if (scope == ActionScope::Instant) {
    static const char* kInstant[] = {"cancelOrder",  "startPause",       "stopPause",
                                     "stateRequest", "factsheetRequest", "clearInstantActions",
                                     "trigger",      "retry",            "skipRetry"};
    for (const char* t : kInstant) {
      if (type == t) return true;
    }
    if (type == "clearZoneActions" || type == "enableZoneSet" || type == "deleteZoneSet") {
      return zones_supported();
    }
    if (type == "startHibernation" || type == "stopHibernation") {
      return config_.enableHibernation;
    }
    return false;
  }
  if (type == "waitForTrigger") {
    return scope == ActionScope::Node || (scope == ActionScope::Zone && zones_supported());
  }
  return false;
}

std::optional<std::string> VehicleCore::check_parameters(const Action& action,
                                                         const ActionDefinition& def) const {
  for (const auto& p : def.parameters) {
    const Json* v = action.parameter(p.key);
    if (!v) {
      if (!p.isOptional.value_or(false)) return "missing parameter '" + p.key + "'";
      continue;
    }
    if (!matches_type(*v, p.valueDataType)) {
      return "parameter '" + p.key + "' must be " + std::string(to_string(p.valueDataType));
    }
  }
  return std::nullopt;
}

std::optional<std::string> VehicleCore::check_action(const Action& action, ActionScope scope,
                                                     const ActionContext& ctx) const {
  if (builtin_known(action.actionType, scope)) {
    if (action.actionType == "waitForTrigger") {
      const Json* v = action.parameter("triggerType");
      if (!v || !v->is_array() || v->empty()) return "waitForTrigger needs triggerType (array)";
      for (const auto& t : *v) {
        if (!t.is_string()) return "triggerType entries must be strings";
      }
    }
    if ((action.actionType == "retry" || action.actionType == "skipRetry") &&
        !string_param(action, "actionId")) {
      return action.actionType + " needs parameter actionId (string)";
    }
    if ((action.actionType == "enableZoneSet" || action.actionType == "deleteZoneSet") &&
        !string_param(action, "zoneSetId")) {
      return action.actionType + " needs parameter zoneSetId (string)";
    }
    if (action.actionType == "cancelOrder" && action.parameter("orderId") &&
        !string_param(action, "orderId")) {
      return "cancelOrder parameter orderId must be a string";
    }
    return std::nullopt;
  }
  auto it = actions_.find(action.actionType);
  if (it == actions_.end()) return "unknown actionType '" + action.actionType + "'";
  const ActionDefinition& def = it->second;
  if (std::find(def.scopes.begin(), def.scopes.end(), scope) == def.scopes.end()) {
    return "actionType '" + action.actionType + "' not allowed in scope " +
           std::string(to_string(scope));
  }
  if (!def.blockingTypes.empty() &&
      std::find(def.blockingTypes.begin(), def.blockingTypes.end(), action.blockingType) ==
          def.blockingTypes.end()) {
    return "blockingType " + std::string(to_string(action.blockingType)) + " not supported";
  }
  if (auto err = check_parameters(action, def)) return err;
  if (def.validate) {
    if (auto err = def.validate(ctx)) return err;
  }
  return std::nullopt;
}

TrackedAction* VehicleCore::find_action(const std::string& id) {
  for (auto* list : {&order_actions_, &instant_actions_, &zone_actions_}) {
    for (auto& a : *list) {
      if (a.action.actionId == id) return &a;
    }
  }
  return nullptr;
}

ActionContext VehicleCore::make_context(const TrackedAction& ta) const {
  ActionContext ctx;
  ctx.action = ta.action;
  ctx.scope = ta.scope;
  if (ta.scope == ActionScope::Node || ta.scope == ActionScope::Edge) ctx.orderId = order_id_;
  ctx.sequenceId = ta.sequenceId;
  ctx.zoneSetId = ta.zoneSetId;
  ctx.zoneId = ta.zoneId;
  return ctx;
}

void VehicleCore::set_status(TrackedAction& ta, ActionStatus status,
                             std::optional<std::string> result) {
  if (ta.state.actionStatus == status && !result) return;
  ta.state.actionStatus = status;
  if (result) ta.state.actionResult = std::move(result);
  dirty_ = true;  // section 6.6: change in actionStates
}

void VehicleCore::start_action(TrackedAction& ta) {
  ta.started = true;
  if (ta.builtin_wait_for_trigger) {
    set_status(ta, ActionStatus::Running);
    return;
  }
  if (!ta.def) {
    set_status(ta, ActionStatus::Failed, std::string("no handler"));
    return;
  }
  set_status(ta, ActionStatus::Running);
  log("action " + ta.action.actionType + " (" + ta.action.actionId + ") started");
  try {
    ta.def->on_start(make_context(ta), make_reporter(ta.action.actionId));
  } catch (const std::exception& e) {
    set_status(ta, ActionStatus::Failed, std::string(e.what()));
  }
}

void VehicleCore::on_action_report(const std::string& id, ActionStatus status,
                                   std::optional<std::string> result) {
  TrackedAction* ta = find_action(id);
  if (!ta || is_terminal(ta->state.actionStatus)) return;
  if (status == ActionStatus::Waiting) return;  // cannot go back to WAITING
  if (status == ActionStatus::Failed && ta->action.retriable.value_or(false)) {
    status = ActionStatus::Retriable;  // table 12
  }
  if (ta->status_before_pause && !is_terminal(status) && status != ActionStatus::Paused) {
    // Paused by startPause: remember the reported status for stopPause.
    ta->status_before_pause = status;
    if (result) ta->state.actionResult = std::move(result);
    return;
  }
  set_status(*ta, status, std::move(result));
  log("action " + ta->action.actionType + " (" + id + ") -> " + std::string(to_string(status)));
  advance();
}

// ---------------------------------------------------------------------------
// Figure 11: queue processing and blocking types
// ---------------------------------------------------------------------------

void VehicleCore::process_action_queue() {
  if (paused_ || hw_paused_) return;
  // Remove FINISHED/FAILED actions from the queue.
  action_queue_.erase(std::remove_if(action_queue_.begin(), action_queue_.end(),
                                     [this](const std::string& id) {
                                       TrackedAction* a = find_action(id);
                                       return !a || is_terminal(a->state.actionStatus);
                                     }),
                      action_queue_.end());
  bool parallel_running = false;
  for (const auto& id : action_queue_) {
    TrackedAction* a = find_action(id);
    const BlockingType bt = a->action.blockingType;
    const bool exclusive = bt == BlockingType::Single || bt == BlockingType::Hard;
    if (a->started) {
      if (exclusive) return;  // an exclusive action runs alone
      parallel_running = true;
      continue;
    }
    if (!exclusive) {
      start_action(*a);  // NONE / SOFT: parallel execution
      if (!is_terminal(a->state.actionStatus)) parallel_running = true;
      continue;
    }
    // SINGLE / HARD: all collected parallel actions shall be finished first.
    if (parallel_running) return;
    start_action(*a);
    return;
  }
}

bool VehicleCore::driving_allowed_by_actions() const {
  // Figure 11: any SOFT or HARD action in the queue stops automatic driving.
  for (const auto& id : action_queue_) {
    for (const auto& a : order_actions_) {
      if (a.action.actionId != id || is_terminal(a.state.actionStatus)) continue;
      if (a.action.blockingType == BlockingType::Soft || a.action.blockingType == BlockingType::Hard)
        return false;
    }
  }
  return true;
}

void VehicleCore::finish_edge_actions(std::uint32_t edge_seq) {
  // Section 6.6.2: actions active on the edge shall be finished when it is left.
  for (auto& a : order_actions_) {
    if (a.scope != ActionScope::Edge || a.sequenceId != edge_seq) continue;
    if (is_terminal(a.state.actionStatus)) continue;
    if (a.started) {
      if (a.def && a.def->on_cancel) a.def->on_cancel(a.action.actionId);
      set_status(a, ActionStatus::Finished, a.state.actionResult);
    } else {
      set_status(a, ActionStatus::Failed, std::string("edge left before the action started"));
    }
  }
}

void VehicleCore::cancel_running_order_actions(bool /*fail_noncancelable_waiting*/) {
  // Sections 6.1.3 and 6.6.7.
  for (auto& a : order_actions_) {
    const auto s = a.state.actionStatus;
    if (is_terminal(s)) continue;
    if (s == ActionStatus::Waiting || s == ActionStatus::Retriable) {
      set_status(a, ActionStatus::Failed);
      continue;
    }
    if (a.cancel_allowed()) {
      if (a.def && a.def->on_cancel) a.def->on_cancel(a.action.actionId);
      a.status_before_pause.reset();
      set_status(a, ActionStatus::Failed);
    }
    // cancelAllowed = false: keeps running and reports its real terminal state.
  }
}

void VehicleCore::check_cancel_done() {
  if (!cancel_action_id_) return;
  if (stop_pending_ || navigating_) return;
  const bool actions_done =
      std::all_of(order_actions_.begin(), order_actions_.end(),
                  [](const TrackedAction& a) { return is_terminal(a.state.actionStatus); });
  if (!actions_done) return;
  // Clear the order; orderId and orderUpdateId are kept (6.1.3, 6.6.7).
  nodes_.clear();
  edges_.clear();
  entered_edge_seq_.reset();
  action_queue_.clear();
  remove_all_requests(false, "cancelOrder");
  order_canceled_ = true;
  if (TrackedAction* c = find_action(*cancel_action_id_)) set_status(*c, ActionStatus::Finished);
  log("order " + order_id_ + " canceled");
  cancel_action_id_.reset();
  dirty_ = true;
}

void VehicleCore::pause_actions() {
  for (auto* list : {&order_actions_, &instant_actions_, &zone_actions_}) {
    for (auto& a : *list) {
      const auto s = a.state.actionStatus;
      if ((s == ActionStatus::Running || s == ActionStatus::Initializing) && a.pause_allowed()) {
        if (a.def && a.def->on_pause) a.def->on_pause(a.action.actionId);
        a.status_before_pause = s;
        set_status(a, ActionStatus::Paused);
      }
    }
  }
}

void VehicleCore::resume_actions() {
  for (auto* list : {&order_actions_, &instant_actions_, &zone_actions_}) {
    for (auto& a : *list) {
      if (!a.status_before_pause) continue;
      const ActionStatus before = *a.status_before_pause;
      a.status_before_pause.reset();
      if (is_terminal(a.state.actionStatus)) continue;
      if (a.def && a.def->on_resume) a.def->on_resume(a.action.actionId);
      set_status(a, before);
    }
  }
}

void VehicleCore::on_hardware_paused(bool paused) {
  if (hw_paused_ == paused) return;
  hw_paused_ = paused;
  if (paused) {
    if (!paused_) {
      if (navigating_) driver_->pause();
      pause_actions();
    }
  } else if (!paused_) {
    if (navigating_) driver_->resume();
    resume_actions();
  }
  dirty_ = true;
  advance();
}

void VehicleCore::on_local_trigger(const std::string& type) {
  for (auto* list : {&order_actions_, &zone_actions_}) {
    for (auto& a : *list) {
      if (a.builtin_wait_for_trigger && a.state.actionStatus == ActionStatus::Running &&
          trigger_types_contain(a.action, type)) {
        set_status(a, ActionStatus::Finished);
      }
    }
  }
  advance();
}

void VehicleCore::on_new_base_request(bool request) {
  if (new_base_request_ != request) {
    new_base_request_ = request;
    dirty_ = true;
  }
}

void VehicleCore::check_states_full() {
  Error e;
  e.errorLevel = ErrorLevel::Urgent;
  if (instant_actions_.size() > config_.maxInstantActionStates) {
    e.errorType = "INSTANT_ACTION_STATES_FULL";
    add_error(e, ErrorScope::Internal, "INSTANT_ACTION_STATES_FULL");
  } else {
    clear_error_key("INSTANT_ACTION_STATES_FULL");
  }
  if (zone_actions_.size() > config_.maxZoneActionStates) {
    e.errorType = "ZONE_ACTION_STATES_FULL";
    add_error(e, ErrorScope::Internal, "ZONE_ACTION_STATES_FULL");
  } else {
    clear_error_key("ZONE_ACTION_STATES_FULL");
  }
}

// ---------------------------------------------------------------------------
// instantActions
// ---------------------------------------------------------------------------

void VehicleCore::handle_instant_actions(const std::string& payload) {
  dirty_ = true;
  InstantActions msg;
  try {
    msg = parse<InstantActions>(payload);
  } catch (const ParseError& e) {
    if (hibernating_) return;
    Error err;
    err.errorType = "INVALID_INSTANT_ACTION";
    err.errorLevel = ErrorLevel::Warning;
    err.errorDescription = std::string("malformed instantActions message: ") + e.what();
    add_error(std::move(err), ErrorScope::UntilInstantAccepted);
    return;
  }
  for (const auto& action : msg.actions) {
    if (hibernating_ && action.actionType != "stopHibernation") {
      log("instant action " + action.actionType + " ignored while HIBERNATING");
      continue;
    }
    if (std::any_of(instant_actions_.begin(), instant_actions_.end(),
                    [&action](const TrackedAction& a) {
                      return a.action.actionId == action.actionId;
                    })) {
      log("instant action " + action.actionId + " already known, ignored");
      continue;
    }
    TrackedAction ta;
    ta.action = action;
    ta.scope = ActionScope::Instant;
    ta.state = ActionState{action.actionId, action.actionType, action.actionDescriptor,
                           ActionStatus::Waiting, {}};
    auto it = actions_.find(action.actionType);
    ta.def = it != actions_.end() ? &it->second : nullptr;

    ActionContext ctx;
    ctx.action = action;
    ctx.scope = ActionScope::Instant;
    auto invalid = check_action(action, ActionScope::Instant, ctx);
    if (invalid) {
      // Section 6.2.1: INVALID_INSTANT_ACTION, WARNING, actionId as reference.
      ta.state.actionStatus = ActionStatus::Failed;
      ta.state.actionResult = *invalid;
      instant_actions_.push_back(std::move(ta));
      Error err;
      err.errorType = "INVALID_INSTANT_ACTION";
      err.errorLevel = ErrorLevel::Warning;
      err.errorReferences = std::vector<ErrorReference>{ref("actionId", action.actionId)};
      err.errorDescription = *invalid;
      add_error(std::move(err), ErrorScope::UntilInstantAccepted);
      continue;
    }
    clear_errors(ErrorScope::UntilInstantAccepted);  // "until new instant action is accepted"
    log("instant action " + action.actionType + " (" + action.actionId + ")");
    instant_actions_.push_back(std::move(ta));
    TrackedAction& stored = instant_actions_.back();
    bool accepted = true;
    std::string reason;
    if (!handle_builtin_instant(stored, accepted, reason)) {
      start_action(stored);
    }
  }
  check_states_full();
  advance();
}

// Returns true if the action is a built-in and has been handled.
bool VehicleCore::handle_builtin_instant(TrackedAction& ta, bool& /*accepted*/,
                                         std::string& /*reason*/) {
  const std::string& type = ta.action.actionType;
  const std::string id = ta.action.actionId;  // copy: vectors may grow below
  auto self = [this, &id]() -> TrackedAction& { return *find_action(id); };

  if (type == "cancelOrder") {
    ta.started = true;
    const std::string* wanted = string_param(ta.action, "orderId");
    if (cancel_action_id_) {
      set_status(ta, ActionStatus::Failed, std::string("order is already being canceled"));
      return true;
    }
    // 6.1.3.2: idle or orderId mismatch -> FAILED + NO_ORDER_TO_CANCEL.
    if (is_idle() || (wanted && *wanted != order_id_)) {
      set_status(ta, ActionStatus::Failed);
      Error err;
      err.errorType = "NO_ORDER_TO_CANCEL";
      err.errorLevel = ErrorLevel::Warning;
      err.errorReferences = std::vector<ErrorReference>{ref("actionId", id)};
      add_error(std::move(err), ErrorScope::UntilOrderAccepted);
      return true;
    }
    set_status(ta, ActionStatus::Running);
    cancel_action_id_ = id;
    cancel_running_order_actions(true);
    action_queue_.clear();
    if (navigating_) {
      stop_pending_ = true;
      navigating_ = false;
      driver_->cancel();
    }
    check_cancel_done();
    return true;
  }
  if (type == "startPause") {
    ta.started = true;
    if (!paused_) {
      paused_ = true;
      if (!hw_paused_) {
        if (navigating_) driver_->pause();
        pause_actions();
      }
    }
    set_status(self(), ActionStatus::Finished);
    return true;
  }
  if (type == "stopPause") {
    ta.started = true;
    if (paused_) {
      paused_ = false;
      if (!hw_paused_) {
        if (navigating_) driver_->resume();
        resume_actions();
      }
    }
    set_status(self(), ActionStatus::Finished);
    return true;
  }
  if (type == "stateRequest") {
    ta.started = true;
    set_status(ta, ActionStatus::Finished);
    force_publish_ = true;
    return true;
  }
  if (type == "factsheetRequest") {
    ta.started = true;
    publish_factsheet();
    set_status(ta, ActionStatus::Finished);
    return true;
  }
  if (type == "clearInstantActions") {
    ta.started = true;
    instant_actions_.erase(
        std::remove_if(instant_actions_.begin(), instant_actions_.end(),
                       [&id](const TrackedAction& a) {
                         return a.action.actionId != id && is_terminal(a.state.actionStatus);
                       }),
        instant_actions_.end());
    set_status(self(), ActionStatus::Finished);
    return true;
  }
  if (type == "clearZoneActions") {
    ta.started = true;
    zone_actions_.erase(std::remove_if(zone_actions_.begin(), zone_actions_.end(),
                                       [](const TrackedAction& a) {
                                         return is_terminal(a.state.actionStatus);
                                       }),
                        zone_actions_.end());
    set_status(self(), ActionStatus::Finished);
    return true;
  }
  if (type == "trigger") {
    ta.started = true;
    bool any = false;
    for (auto* list : {&order_actions_, &zone_actions_}) {
      for (auto& a : *list) {
        if (a.builtin_wait_for_trigger && a.state.actionStatus == ActionStatus::Running &&
            trigger_types_contain(a.action, "FLEET_CONTROL")) {
          set_status(a, ActionStatus::Finished);
          any = true;
        }
      }
    }
    set_status(self(), any ? ActionStatus::Finished : ActionStatus::Failed);
    return true;
  }
  if (type == "retry" || type == "skipRetry") {
    ta.started = true;
    const std::string target_id = *string_param(ta.action, "actionId");
    TrackedAction* target = find_action(target_id);
    if (!target || target->state.actionStatus != ActionStatus::Retriable) {
      set_status(self(), ActionStatus::Failed,
                 std::string("no action ") + target_id + " in state RETRIABLE");
      return true;
    }
    if (type == "skipRetry") {
      set_status(*target, ActionStatus::Failed);
    } else {
      start_action(*target);
    }
    set_status(self(), ActionStatus::Finished);
    return true;
  }
  if (type == "enableZoneSet" || type == "deleteZoneSet") {
    ta.started = true;
    const std::string zs = *string_param(ta.action, "zoneSetId");
    auto it = zone_sets_.find(zs);
    if (it == zone_sets_.end()) {
      set_status(ta, ActionStatus::Failed, std::string("unknown zoneSetId ") + zs);
      return true;
    }
    if (type == "enableZoneSet") {
      // Only one enabled zone set per mapId (6.4.2).
      const std::string map = it->second.first.mapId;
      for (auto& [other_id, other] : zone_sets_) {
        if (other.first.mapId == map) other.second = ZoneSetStatus::Disabled;
      }
      it->second.second = ZoneSetStatus::Enabled;
    } else {
      zone_sets_.erase(it);
    }
    set_status(ta, ActionStatus::Finished);
    notify_zone_sets();
    dirty_ = true;
    return true;
  }
  if (type == "startHibernation") {
    ta.started = true;
    clear_order("startHibernation");
    set_status(ta, ActionStatus::Finished);
    // Report FINISHED before going quiet (table 4), then HIBERNATING.
    publish_state();
    publish_connection(ConnectionState::Hibernating);
    hibernating_ = true;
    return true;
  }
  if (type == "stopHibernation") {
    ta.started = true;
    if (hibernating_) {
      hibernating_ = false;
      publish_connection(ConnectionState::Online);
    }
    set_status(ta, ActionStatus::Finished);
    force_publish_ = true;
    return true;
  }
  return false;
}

// ---------------------------------------------------------------------------
// Zone actions
// ---------------------------------------------------------------------------

void VehicleCore::on_execute_zone_actions(const std::string& zoneSetId, const std::string& zoneId,
                                          ZoneActionPhase phase) {
  auto it = zone_sets_.find(zoneSetId);
  if (it == zone_sets_.end() || it->second.second != ZoneSetStatus::Enabled) {
    log("execute_zone_actions: zone set " + zoneSetId + " not enabled");
    return;
  }
  const Zone* zone = nullptr;
  for (const auto& z : it->second.first.zones) {
    if (z.zoneId == zoneId) zone = &z;
  }
  if (!zone || zone->zoneType != ZoneType::Action) {
    log("execute_zone_actions: " + zoneId + " is not an ACTION zone");
    return;
  }
  const auto& list = phase == ZoneActionPhase::Entry    ? zone->entryActions
                     : phase == ZoneActionPhase::During ? zone->duringActions
                                                        : zone->exitActions;
  if (!list) return;
  const char* phase_name = phase == ZoneActionPhase::Entry    ? "entry"
                           : phase == ZoneActionPhase::During ? "during"
                                                              : "exit";
  std::vector<std::string> ids;
  for (const auto& za : *list) {
    TrackedAction ta;
    // Section 7.6: the mobile robot generates the actionId of zone actions.
    ta.action.actionId = zoneSetId + ":" + zoneId + ":" + phase_name + ":" +
                         std::to_string(++zone_action_counter_);
    ta.action.actionType = za.actionType;
    ta.action.actionDescriptor = za.actionDescriptor;
    ta.action.blockingType = za.blockingType;
    ta.action.actionParameters = za.actionParameters;
    ta.action.retriable = za.retriable;
    ta.scope = ActionScope::Zone;
    ta.zoneSetId = zoneSetId;
    ta.zoneId = zoneId;
    ta.state = ActionState{ta.action.actionId, za.actionType, za.actionDescriptor,
                           ActionStatus::Waiting, {}};
    auto dit = actions_.find(za.actionType);
    ta.def = dit != actions_.end() ? &dit->second : nullptr;
    ta.builtin_wait_for_trigger = za.actionType == "waitForTrigger";
    ActionContext ctx = make_context(ta);
    if (auto invalid = check_action(ta.action, ActionScope::Zone, ctx)) {
      ta.state.actionStatus = ActionStatus::Failed;
      ta.state.actionResult = *invalid;
      zone_actions_.push_back(std::move(ta));
      continue;
    }
    ids.push_back(ta.action.actionId);
    zone_actions_.push_back(std::move(ta));
  }
  for (const auto& id : ids) {
    if (TrackedAction* a = find_action(id)) start_action(*a);
  }
  dirty_ = true;
  check_states_full();
}

}  // namespace vda5050::detail
