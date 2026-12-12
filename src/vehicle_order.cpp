// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// Order acceptance (section 6.1.2, figure 8), rejection (6.1.4), traversal
// (6.6.2) and clearing (6.6.7).
#include <algorithm>
#include <cmath>
#include <set>

#include "vehicle_core.hpp"

namespace vda5050::detail {
namespace {

ErrorReference ref(std::string key, std::string value) {
  return ErrorReference{std::move(key), std::move(value)};
}

std::vector<ErrorReference> order_refs(const std::string& orderId, std::uint32_t updateId) {
  return {ref("orderId", orderId), ref("orderUpdateId", std::to_string(updateId))};
}

double normalize_angle(double a) {
  while (a > M_PI) a -= 2 * M_PI;
  while (a < -M_PI) a += 2 * M_PI;
  return a;
}

}  // namespace

bool VehicleCore::mode_accepts_orders() const {
  // Table 11: orders allowed in AUTOMATIC, SEMIAUTOMATIC and INTERVENED.
  const auto m = last_status_.operatingMode;
  return m == OperatingMode::Automatic || m == OperatingMode::Semiautomatic ||
         m == OperatingMode::Intervened;
}

bool VehicleCore::mode_allows_driving() const {
  const auto m = last_status_.operatingMode;
  return m == OperatingMode::Automatic || m == OperatingMode::Semiautomatic;
}

bool VehicleCore::is_idle() const {
  // Section 6.6.8.
  if (!nodes_.empty() || !edges_.empty()) return false;
  return std::all_of(order_actions_.begin(), order_actions_.end(),
                     [](const TrackedAction& a) { return is_terminal(a.state.actionStatus); });
}

std::pair<std::string, std::uint32_t> VehicleCore::decision_point() const {
  // Last node of the base: the last released node still ahead, or the last
  // traversed node if the base has been completed.
  for (auto it = nodes_.rbegin(); it != nodes_.rend(); ++it) {
    if (it->released) return {it->nodeId, it->sequenceId};
  }
  return {last_node_id_, last_node_seq_};
}

void VehicleCore::reject_order(const std::string& type, ErrorLevel level,
                               std::vector<ErrorReference> refs, const std::string& description,
                               ErrorScope scope) {
  Error e;
  e.errorType = type;
  e.errorLevel = level;
  if (!refs.empty()) e.errorReferences = std::move(refs);
  if (!description.empty()) e.errorDescription = description;
  log("order rejected: " + type + (description.empty() ? "" : " - " + description));
  add_error(std::move(e), scope);
}

std::optional<std::string> VehicleCore::validate_structure(const Order& o) const {
  // Section 6.1.1.
  if (o.nodes.empty()) return "order needs at least one node";
  if (o.edges.size() + 1 != o.nodes.size()) return "number of edges must be number of nodes - 1";
  const std::uint32_t base = o.nodes.front().sequenceId;
  for (std::size_t i = 0; i < o.nodes.size(); ++i) {
    if (o.nodes[i].sequenceId != base + 2 * i) {
      return "node sequenceIds must be continuous (" + o.nodes[i].nodeId + ")";
    }
  }
  for (std::size_t i = 0; i < o.edges.size(); ++i) {
    if (o.edges[i].sequenceId != base + 2 * i + 1) {
      return "edge sequenceIds must be continuous (" + o.edges[i].edgeId + ")";
    }
  }
  if (!o.nodes.front().released) return "first node must be released";
  // Released elements first, then the horizon; edges only between released nodes.
  bool horizon = false;
  for (std::size_t i = 0; i < o.nodes.size(); ++i) {
    if (i > 0) {
      const Edge& e = o.edges[i - 1];
      if (e.released && horizon) return "released edge after the horizon: " + e.edgeId;
      if (!e.released) horizon = true;
      if (e.released && (!o.nodes[i - 1].released || !o.nodes[i].released)) {
        return "edge " + e.edgeId + " is released but one of its nodes is not";
      }
    }
    if (o.nodes[i].released && horizon) {
      return "released node after the horizon: " + o.nodes[i].nodeId;
    }
    if (!o.nodes[i].released) horizon = true;
  }
  // actionIds must be unique (they key the actionStates).
  std::set<std::string> ids;
  auto check = [&ids](const std::vector<Action>& actions) -> std::optional<std::string> {
    for (const auto& a : actions) {
      if (!ids.insert(a.actionId).second) return "duplicate actionId " + a.actionId;
    }
    return std::nullopt;
  };
  for (const auto& n : o.nodes) {
    if (auto err = check(n.actions)) return err;
  }
  for (const auto& e : o.edges) {
    if (auto err = check(e.actions)) return err;
  }
  return std::nullopt;
}

std::optional<std::string> VehicleCore::find_unsupported_parameter(const Order& o) const {
  // Section 7.1.1: optional fields not listed in the factsheet are not supported.
  std::set<std::string> supported;
  for (const auto& p : config_.optionalParameters) supported.insert(p.parameter);
  auto check = [&supported](bool present, const char* name) -> std::optional<std::string> {
    if (present && !supported.count(name)) return std::string(name);
    return std::nullopt;
  };
  for (const auto& n : o.nodes) {
    std::optional<std::string> r;
    if (n.nodePosition) {
      const auto& p = *n.nodePosition;
      if ((r = check(true, "order.nodes.nodePosition"))) return r;
      if ((r = check(p.theta.has_value(), "order.nodes.nodePosition.theta"))) return r;
      if ((r = check(p.allowedDeviationXY.has_value(),
                     "order.nodes.nodePosition.allowedDeviationXY")))
        return r;
      if ((r = check(p.allowedDeviationTheta.has_value(),
                     "order.nodes.nodePosition.allowedDeviationTheta")))
        return r;
    }
  }
  for (const auto& e : o.edges) {
    std::optional<std::string> r;
    if ((r = check(e.maximumSpeed.has_value(), "order.edges.maximumSpeed"))) return r;
    if ((r = check(e.maximumMobileRobotHeight.has_value(), "order.edges.maximumMobileRobotHeight")))
      return r;
    if ((r = check(e.minimumLoadHandlingDeviceHeight.has_value(),
                   "order.edges.minimumLoadHandlingDeviceHeight")))
      return r;
    if ((r = check(e.orientation.has_value(), "order.edges.orientation"))) return r;
    if ((r = check(e.orientationType.has_value(), "order.edges.orientationType"))) return r;
    if ((r = check(e.direction.has_value(), "order.edges.direction"))) return r;
    if ((r = check(e.reachOrientationBeforeEntering.has_value(),
                   "order.edges.reachOrientationBeforeEntering")))
      return r;
    if ((r = check(e.maximumRotationSpeed.has_value(), "order.edges.maximumRotationSpeed")))
      return r;
    if ((r = check(e.trajectory.has_value(), "order.edges.trajectory"))) return r;
    if ((r = check(e.length.has_value(), "order.edges.length"))) return r;
    if ((r = check(e.corridor.has_value(), "order.edges.corridor"))) return r;
  }
  return std::nullopt;
}

std::optional<std::pair<std::string, std::string>> VehicleCore::find_invalid_order_action(
    const Order& o) const {
  auto check_list = [&](const std::vector<Action>& actions, ActionScope scope,
                        std::uint32_t seq) -> std::optional<std::pair<std::string, std::string>> {
    for (const auto& a : actions) {
      ActionContext ctx;
      ctx.action = a;
      ctx.scope = scope;
      ctx.orderId = o.orderId;
      ctx.sequenceId = seq;
      if (auto why = check_action(a, scope, ctx)) return std::make_pair(a.actionId, *why);
    }
    return std::nullopt;
  };
  // The stitching node of an update is resent unchanged and not executed again.
  const bool is_update = o.orderId == order_id_ && !order_id_.empty();
  for (std::size_t i = 0; i < o.nodes.size(); ++i) {
    if (is_update && i == 0) continue;
    if (auto r = check_list(o.nodes[i].actions, ActionScope::Node, o.nodes[i].sequenceId)) return r;
  }
  for (const auto& e : o.edges) {
    if (auto r = check_list(e.actions, ActionScope::Edge, e.sequenceId)) return r;
  }
  return std::nullopt;
}

bool VehicleCore::start_node_reachable(const Node& node) {
  if (auto r = driver_->is_start_node_reachable(node)) return *r;
  // Section 6.1.1: standing on the node or inside its deviation range.
  if (!have_status_) poll_status(false);
  const auto& pos = last_status_.position;
  if (!node.nodePosition) {
    // Line-guided robots without positions: the node has to be the last node.
    return !last_node_id_.empty() && node.nodeId == last_node_id_;
  }
  if (!pos) return false;
  const auto& np = *node.nodePosition;
  if (np.mapId != pos->mapId) return false;
  const double dx = pos->x - np.x;
  const double dy = pos->y - np.y;
  bool inside = false;
  const auto& dev = np.allowedDeviationXY;
  if (dev && dev->a > 0.0 && dev->b > 0.0) {
    const double c = std::cos(dev->theta);
    const double s = std::sin(dev->theta);
    const double u = dx * c + dy * s;
    const double v = -dx * s + dy * c;
    inside = (u * u) / (dev->a * dev->a) + (v * v) / (dev->b * dev->b) <= 1.0;
  }
  if (!inside) inside = std::hypot(dx, dy) <= config_.defaultNodeTolerance;
  if (!inside) return false;
  if (np.theta) {
    const double tol = np.allowedDeviationTheta.value_or(config_.defaultThetaTolerance);
    if (std::fabs(normalize_angle(pos->theta - *np.theta)) > std::max(tol, 1e-6)) return false;
  }
  return true;
}

void VehicleCore::handle_order(const std::string& payload) {
  dirty_ = true;  // section 6.6: receiving an order triggers a state message
  Json j;
  Order order;
  try {
    j = Json::parse(payload);
    order = from_json_value<Order>(j);
  } catch (const std::exception& e) {
    // 6.1.4.1 malformed order. Reference orderId/orderUpdateId if readable.
    std::vector<ErrorReference> refs;
    if (j.is_object()) {
      if (j.contains("orderId") && j["orderId"].is_string()) {
        refs.push_back(ref("orderId", j["orderId"].get<std::string>()));
      }
      if (j.contains("orderUpdateId") && j["orderUpdateId"].is_number_unsigned()) {
        refs.push_back(ref("orderUpdateId", std::to_string(j["orderUpdateId"].get<std::uint64_t>())));
      }
    }
    reject_order("VALIDATION_FAILURE", ErrorLevel::Warning, refs, e.what());
    return;
  }
  const auto refs = order_refs(order.orderId, order.orderUpdateId);
  log("order " + order.orderId + "/" + std::to_string(order.orderUpdateId) + " received (" +
      std::to_string(order.nodes.size()) + " nodes)");

  // (1) valid?
  if (auto err = validate_structure(order)) {
    reject_order("VALIDATION_FAILURE", ErrorLevel::Warning, refs, *err);
    return;
  }
  // 6.1.4.9 operating mode
  if (!mode_accepts_orders()) {
    reject_order("MOBILE_ROBOT_NOT_AVAILABLE", ErrorLevel::Warning, {ref("orderId", order.orderId)},
                 "operating mode does not allow orders", ErrorScope::UntilModeAllowsOrders);
    return;
  }
  // 6.1.4.2 optional fields the robot cannot use
  if (auto param = find_unsupported_parameter(order)) {
    reject_order("UNSUPPORTED_PARAMETER", ErrorLevel::Critical, {ref("parameter", *param)},
                 "optional parameter not supported");
    return;
  }
  // 6.1.4.3 actions the robot cannot perform
  if (auto bad = find_invalid_order_action(order)) {
    reject_order("INVALID_ORDER_ACTION", ErrorLevel::Warning, {ref("actionId", bad->first)},
                 bad->second);
    return;
  }
  // 6.1.4.10 unknown mapId (checked against StatusProvider maps if it reports any)
  if (last_status_.maps && !last_status_.maps->empty()) {
    for (const auto& n : order.nodes) {
      if (!n.nodePosition) continue;
      const bool known = std::any_of(
          last_status_.maps->begin(), last_status_.maps->end(), [&n](const MapInfo& m) {
            return m.mapId == n.nodePosition->mapId && m.mapStatus == MapStatus::Enabled;
          });
      if (!known) {
        reject_order("UNKNOWN_MAP_ID", ErrorLevel::Warning, {ref("orderId", order.orderId)},
                     "unknown mapId " + n.nodePosition->mapId);
        return;
      }
    }
  }
  // 6.1.4.11 edge orientation
  for (const auto& e : order.edges) {
    if (e.orientation && !driver_->can_reach_orientation(e)) {
      reject_order("ORIENTATION_UNREACHABLE", ErrorLevel::Warning, {ref("edgeId", e.edgeId)},
                   "edge orientation cannot be reached");
      return;
    }
  }

  Json content = j;
  for (const char* k : {"headerId", "timestamp", "version", "manufacturer", "serialNumber"}) {
    content.erase(k);
  }

  // (2) new order or update of the current order?
  if (order.orderId != order_id_ || order_id_.empty()) {
    // (3) idle and not waiting for an update?
    if (!is_idle()) {
      reject_order("OTHER_ORDER_ACTIVE", ErrorLevel::Warning, {ref("orderId", order.orderId)},
                   "order " + order_id_ + " is still active");
      return;
    }
    // (4) orderUpdateId 0? (no dedicated error type in table 9)
    if (order.orderUpdateId != 0) {
      reject_order("VALIDATION_FAILURE", ErrorLevel::Warning, refs,
                   "a new order must start with orderUpdateId 0");
      return;
    }
    if (order.nodes.front().sequenceId != 0) {
      reject_order("VALIDATION_FAILURE", ErrorLevel::Warning, refs,
                   "the first node of a new order has sequenceId 0");
      return;
    }
    // (5) start node close enough?
    if (!start_node_reachable(order.nodes.front())) {
      reject_order("START_NODE_OUT_OF_RANGE", ErrorLevel::Warning, {ref("orderId", order.orderId)},
                   "first node " + order.nodes.front().nodeId + " is not trivially reachable");
      return;
    }
    if (!driver_->can_reach_all_nodes(order)) {
      reject_order("NO_ROUTE_TO_TARGET", ErrorLevel::Warning, {ref("orderId", order.orderId)},
                   "at least one node is not reachable");
      return;
    }
    accept_new_order(order, std::move(content));
    return;
  }

  // Update of the current order.
  // (6) deprecated?
  if (order.orderUpdateId < order_update_id_) {
    reject_order("OUTDATED_ORDER_UPDATE", ErrorLevel::Warning, refs,
                 "current orderUpdateId is " + std::to_string(order_update_id_));
    return;
  }
  // (7) following cancelOrder?
  if (order_canceled_) {
    reject_order("ORDER_UPDATE_FOLLOWING_CANCEL", ErrorLevel::Warning, refs,
                 "order " + order_id_ + " was canceled");
    return;
  }
  // (8) already on the robot?
  if (order.orderUpdateId == order_update_id_) {
    if (content == order_content_) {
      log("duplicate order update ignored");
      return;
    }
    reject_order("SAME_ORDER_UPDATE_ID", ErrorLevel::Warning, refs,
                 "same orderUpdateId with different content");
    return;
  }
  // (9)/(10) valid continuation: first node == current decision point.
  const auto dp = decision_point();
  const Node& first = order.nodes.front();
  if (first.nodeId != dp.first || first.sequenceId != dp.second) {
    // Table 9 has no dedicated error type for this case.
    reject_order("VALIDATION_FAILURE", ErrorLevel::Warning, refs,
                 "first node " + first.nodeId + "/" + std::to_string(first.sequenceId) +
                     " is not the decision point " + dp.first + "/" + std::to_string(dp.second));
    return;
  }
  // actionIds of the update must not collide with existing ones (stitching node excluded).
  for (std::size_t i = 0; i < order.nodes.size() + order.edges.size(); ++i) {
    const std::vector<Action>& acts =
        i < order.nodes.size() ? order.nodes[i].actions : order.edges[i - order.nodes.size()].actions;
    if (i == 0) continue;
    for (const auto& a : acts) {
      for (const auto& existing : order_actions_) {
        const bool in_horizon =
            existing.state.actionStatus == ActionStatus::Waiting && existing.sequenceId &&
            *existing.sequenceId > dp.second;
        if (existing.action.actionId == a.actionId && !in_horizon) {
          reject_order("VALIDATION_FAILURE", ErrorLevel::Warning, refs,
                       "actionId " + a.actionId + " already used in this order");
          return;
        }
      }
    }
  }
  if (!driver_->can_reach_all_nodes(order)) {
    reject_order("NO_ROUTE_TO_TARGET", ErrorLevel::Warning, {ref("orderId", order.orderId)},
                 "at least one node is not reachable");
    return;
  }
  accept_order_update(order, std::move(content));
}

void VehicleCore::add_order_action_states(const Node& node) {
  for (const auto& a : node.actions) {
    TrackedAction t;
    t.action = a;
    t.scope = ActionScope::Node;
    t.sequenceId = node.sequenceId;
    t.state = ActionState{a.actionId, a.actionType, a.actionDescriptor, ActionStatus::Waiting, {}};
    auto it = actions_.find(a.actionType);
    t.def = it != actions_.end() ? &it->second : nullptr;
    t.builtin_wait_for_trigger = a.actionType == "waitForTrigger";
    order_actions_.push_back(std::move(t));
  }
}

void VehicleCore::add_order_action_states(const Edge& edge) {
  for (const auto& a : edge.actions) {
    TrackedAction t;
    t.action = a;
    t.scope = ActionScope::Edge;
    t.sequenceId = edge.sequenceId;
    t.state = ActionState{a.actionId, a.actionType, a.actionDescriptor, ActionStatus::Waiting, {}};
    auto it = actions_.find(a.actionType);
    t.def = it != actions_.end() ? &it->second : nullptr;
    order_actions_.push_back(std::move(t));
  }
}

void VehicleCore::accept_new_order(const Order& order, Json content) {
  clear_errors(ErrorScope::UntilOrderAccepted);
  order_id_ = order.orderId;
  order_update_id_ = order.orderUpdateId;
  order_canceled_ = false;
  order_content_ = std::move(content);
  // "delete states of previous order"
  order_actions_.clear();
  action_queue_.clear();
  entered_edge_seq_.reset();
  // The first node is trivially reachable: it counts as traversed (6.1.1, 6.6.2).
  const Node& first = order.nodes.front();
  last_node_id_ = first.nodeId;
  last_node_seq_ = first.sequenceId;
  last_node_ = first;
  nodes_.assign(order.nodes.begin() + 1, order.nodes.end());
  edges_.assign(order.edges.begin(), order.edges.end());
  for (const auto& n : order.nodes) add_order_action_states(n);
  for (const auto& e : order.edges) add_order_action_states(e);
  for (const auto& a : first.actions) action_queue_.push_back(a.actionId);
  log("order " + order_id_ + "/" + std::to_string(order_update_id_) + " accepted");
  dirty_ = true;
  advance();
}

void VehicleCore::accept_order_update(const Order& order, Json content) {
  clear_errors(ErrorScope::UntilOrderAccepted);
  // Clear the horizon (figure 8, step 9) and its WAITING action states (6.6.9.1).
  std::set<std::uint32_t> removed;
  for (const auto& n : nodes_) {
    if (!n.released) removed.insert(n.sequenceId);
  }
  for (const auto& e : edges_) {
    if (!e.released) removed.insert(e.sequenceId);
  }
  nodes_.erase(std::remove_if(nodes_.begin(), nodes_.end(), [](const Node& n) { return !n.released; }),
               nodes_.end());
  edges_.erase(std::remove_if(edges_.begin(), edges_.end(), [](const Edge& e) { return !e.released; }),
               edges_.end());
  order_actions_.erase(std::remove_if(order_actions_.begin(), order_actions_.end(),
                                      [&removed](const TrackedAction& a) {
                                        return a.sequenceId && removed.count(*a.sequenceId);
                                      }),
                       order_actions_.end());
  // Append; the stitching node (nodes[0]) is already known and not executed again.
  for (std::size_t i = 1; i < order.nodes.size(); ++i) {
    nodes_.push_back(order.nodes[i]);
    add_order_action_states(order.nodes[i]);
  }
  for (const auto& e : order.edges) {
    edges_.push_back(e);
    add_order_action_states(e);
  }
  order_update_id_ = order.orderUpdateId;
  order_content_ = std::move(content);
  log("order update " + order_id_ + "/" + std::to_string(order_update_id_) + " accepted");
  dirty_ = true;
  advance();
}

Node VehicleCore::last_node_as_node() const {
  if (last_node_ && last_node_->nodeId == last_node_id_ && last_node_->sequenceId == last_node_seq_) {
    return *last_node_;
  }
  Node n;
  n.nodeId = last_node_id_;
  n.sequenceId = last_node_seq_;
  return n;
}

NavigationGoal VehicleCore::make_goal(const Edge& edge, const Node& end) const {
  NavigationGoal g;
  g.orderId = order_id_;
  g.orderUpdateId = order_update_id_;
  g.startNode = last_node_as_node();
  g.edge = edge;
  g.endNode = end;
  auto has_stop_action = [](const std::vector<Action>& acts) {
    return std::any_of(acts.begin(), acts.end(), [](const Action& a) {
      return a.blockingType == BlockingType::Soft || a.blockingType == BlockingType::Hard;
    });
  };
  if (has_stop_action(end.actions)) return g;
  for (std::size_t i = 1; i < edges_.size() && i < nodes_.size(); ++i) {
    const Edge& e = edges_[i];
    const Node& n = nodes_[i];
    if (!e.released || !n.released || has_stop_action(e.actions)) break;
    g.lookahead.emplace_back(e, n);
    if (has_stop_action(n.actions)) break;
  }
  return g;
}

void VehicleCore::advance() {
  if (hibernating_) return;
  process_action_queue();
  if (cancel_action_id_) {
    check_cancel_done();
    return;
  }
  if (navigating_ || stop_pending_) return;
  if (paused_ || hw_paused_) return;
  if (has_blocking_error()) return;
  if (!mode_allows_driving()) return;
  if (!driving_allowed_by_actions()) return;
  if (edges_.empty() || nodes_.empty()) return;
  const Edge& e = edges_.front();
  const Node& n = nodes_.front();
  if (!e.released || !n.released || n.sequenceId != e.sequenceId + 1) return;
  if (entered_edge_seq_ != e.sequenceId) {
    // Entering the edge triggers its actions (6.6.2).
    entered_edge_seq_ = e.sequenceId;
    for (const auto& a : e.actions) action_queue_.push_back(a.actionId);
    process_action_queue();
    if (!driving_allowed_by_actions()) return;
  }
  navigating_ = true;
  dirty_ = true;
  log("navigate " + e.edgeId + " -> " + n.nodeId);
  driver_->navigate(make_goal(e, n));
}

void VehicleCore::on_node_reached(std::uint32_t seq) {
  if (nodes_.empty() || nodes_.front().sequenceId != seq) {
    log("node_reached(" + std::to_string(seq) + ") ignored: not the next node");
    return;
  }
  Node node = nodes_.front();
  nodes_.pop_front();
  if (!edges_.empty() && edges_.front().sequenceId + 1 == seq) {
    const std::uint32_t edge_seq = edges_.front().sequenceId;
    edges_.pop_front();
    finish_edge_actions(edge_seq);
  }
  last_node_id_ = node.nodeId;
  last_node_seq_ = node.sequenceId;
  last_node_ = node;
  navigating_ = false;
  entered_edge_seq_.reset();
  log("node " + node.nodeId + "/" + std::to_string(seq) + " traversed");
  if (!cancel_action_id_) {
    for (const auto& a : node.actions) action_queue_.push_back(a.actionId);
  }
  dirty_ = true;
  advance();
}

void VehicleCore::on_navigation_failed(std::uint32_t seq, const std::string& reason) {
  std::string node_id;
  for (const auto& n : nodes_) {
    if (n.sequenceId == seq) node_id = n.nodeId;
  }
  navigating_ = false;
  // Section 6.4.5: NODE_UNREACHABLE, CRITICAL, until a new order is accepted.
  reject_order("NODE_UNREACHABLE", ErrorLevel::Critical, {ref("nodeId", node_id)}, reason);
  if (cancel_action_id_) check_cancel_done();
}

void VehicleCore::on_navigation_stopped() {
  stop_pending_ = false;
  navigating_ = false;
  dirty_ = true;
  advance();
}

void VehicleCore::clear_order(const std::string& reason) {
  // Section 6.6.7 (operating mode change, startHibernation).
  if (nodes_.empty() && edges_.empty() && is_idle()) return;
  log("clearing order: " + reason);
  cancel_running_order_actions(true);
  action_queue_.clear();
  if (navigating_) {
    driver_->cancel();
    stop_pending_ = true;
  }
  navigating_ = false;
  nodes_.clear();
  edges_.clear();
  entered_edge_seq_.reset();
  remove_all_requests(false, reason);
  dirty_ = true;
}

}  // namespace vda5050::detail
