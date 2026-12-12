// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// What the robot code provides to vda5050::Vehicle:
//   - NavigationDriver: drives one edge at a time and reports progress back
//   - StatusProvider:   position, battery, safety, operating mode, loads, maps
//   - ActionDefinition: one entry per action type the robot can execute
//
// All callbacks are invoked from the Vehicle's worker thread (or from the thread
// that calls Vehicle::spin_some() in external threading mode). They must return
// quickly; long work runs elsewhere and reports back through the thread-safe
// Vehicle / ActionReporter methods. Calling those methods from inside a
// callback is allowed (they only enqueue an event).
#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "vda5050/messages.hpp"

namespace vda5050 {

namespace detail {
class VehicleCore;
}

// ----------------------------------------------------------------------------
// Navigation
// ----------------------------------------------------------------------------

/// One released edge to traverse: from startNode over edge to endNode.
struct NavigationGoal {
  std::string orderId;
  std::uint32_t orderUpdateId = 0;
  Node startNode;  ///< last traversed node (may lack position for line-guided robots)
  Edge edge;
  Node endNode;
  /// Further released segments after endNode, for smooth look-ahead planning.
  /// The list stops before the first node/edge that carries a SOFT or HARD
  /// action, because the robot has to stop there.
  std::vector<std::pair<Edge, Node>> lookahead;
};

class NavigationDriver {
 public:
  virtual ~NavigationDriver() = default;

  /// Start driving goal.edge to goal.endNode. Non-blocking. When the kinematic
  /// center is within the node's allowed deviation, call
  /// Vehicle::node_reached(goal.endNode.sequenceId). If the node cannot be
  /// reached, call Vehicle::navigation_failed().
  virtual void navigate(const NavigationGoal& goal) = 0;

  /// startPause: stop automatic driving without dropping the goal.
  virtual void pause() = 0;
  /// stopPause: continue the current goal.
  virtual void resume() = 0;

  /// cancelOrder / order clearing: stop as soon as possible (line-guided robots
  /// may continue to the next node and report it with node_reached()). When the
  /// robot stands still, call Vehicle::navigation_stopped() exactly once.
  virtual void cancel() = 0;

  /// Is the first node of a new order trivially reachable (standing on it or
  /// inside its allowedDeviationXY)? Return std::nullopt to use the built-in
  /// geometric check against StatusProvider position (section 6.1.1).
  virtual std::optional<bool> is_start_node_reachable(const Node& /*node*/) {
    return std::nullopt;
  }
  /// False -> order is rejected with NO_ROUTE_TO_TARGET (section 6.1.4.8).
  virtual bool can_reach_all_nodes(const Order& /*order*/) { return true; }
  /// False -> order is rejected with ORIENTATION_UNREACHABLE (section 6.1.4.11).
  virtual bool can_reach_orientation(const Edge& /*edge*/) { return true; }
};

// ----------------------------------------------------------------------------
// Robot status
// ----------------------------------------------------------------------------

struct RobotStatus {
  std::optional<MobileRobotPosition> position;
  std::optional<Velocity> velocity;
  PowerSupply powerSupply;
  SafetyState safetyState;
  OperatingMode operatingMode = OperatingMode::Automatic;
  /// If not set, Vehicle reports driving = (navigation goal active && not paused).
  std::optional<bool> driving;
  std::optional<double> distanceSinceLastNode;
  std::optional<std::vector<Load>> loads;
  std::optional<std::vector<MapInfo>> maps;
  std::vector<Info> information;
  std::optional<PlannedPath> plannedPath;
  std::optional<IntermediatePath> intermediatePath;
};

class StatusProvider {
 public:
  virtual ~StatusProvider() = default;
  /// Polled from the worker thread (every VehicleConfig::statusPollInterval and
  /// before each state message). Return cached values; do not block.
  virtual RobotStatus status() = 0;
};

// ----------------------------------------------------------------------------
// Actions
// ----------------------------------------------------------------------------

struct ActionContext {
  Action action;
  ActionScope scope = ActionScope::Instant;
  std::string orderId;                     ///< empty for instant/zone actions
  std::optional<std::uint32_t> sequenceId; ///< node/edge sequenceId for order actions
  std::optional<std::string> zoneSetId;    ///< zone actions
  std::optional<std::string> zoneId;       ///< zone actions
};

/// Handle given to an action handler to report progress. Copyable and
/// thread-safe. Reports after the action reached FINISHED/FAILED are ignored.
class ActionReporter {
 public:
  ActionReporter() = default;
  const std::string& action_id() const { return action_id_; }

  void initializing() const { report(ActionStatus::Initializing); }
  void running() const { report(ActionStatus::Running); }
  void paused() const { report(ActionStatus::Paused); }
  void finished(std::optional<std::string> result = std::nullopt) const {
    report(ActionStatus::Finished, std::move(result));
  }
  /// FAILED, or RETRIABLE if the action has retriable = true.
  void failed(std::optional<std::string> result = std::nullopt) const {
    report(ActionStatus::Failed, std::move(result));
  }
  void report(ActionStatus status, std::optional<std::string> result = std::nullopt) const;

 private:
  friend class detail::VehicleCore;
  ActionReporter(std::weak_ptr<detail::VehicleCore> core, std::string action_id)
      : core_(std::move(core)), action_id_(std::move(action_id)) {}
  std::weak_ptr<detail::VehicleCore> core_;
  std::string action_id_;
};

/// Registration of one action type. Also used to fill the factsheet
/// (protocolFeatures.mobileRobotActions).
struct ActionDefinition {
  std::string actionType;
  std::string description;
  std::vector<ActionScope> scopes;          ///< INSTANT, NODE, EDGE, ZONE
  std::vector<BlockingType> blockingTypes;  ///< empty = all allowed
  std::vector<ActionParameterDefinition> parameters;  ///< non-optional ones are required
  std::optional<std::string> resultDescription;
  bool pauseAllowed = false;
  bool cancelAllowed = true;

  /// Optional extra check. Return an error text to reject the action
  /// (INVALID_ORDER_ACTION / INVALID_INSTANT_ACTION), std::nullopt to accept.
  std::function<std::optional<std::string>(const ActionContext&)> validate;
  /// Required. Start the action; report progress through the reporter. The
  /// Vehicle sets the status to RUNNING right before calling this.
  std::function<void(const ActionContext&, ActionReporter)> on_start;
  /// Called for startPause when pauseAllowed (status becomes PAUSED).
  std::function<void(const std::string& actionId)> on_pause;
  /// Called for stopPause (status returns to what it was).
  std::function<void(const std::string& actionId)> on_resume;
  /// Called when the action shall stop (cancelOrder when cancelAllowed, edge
  /// left for edge actions, order cleared). The Vehicle sets the final status.
  std::function<void(const std::string& actionId)> on_cancel;
};

// ----------------------------------------------------------------------------
// Request/response (zones, corridors)
// ----------------------------------------------------------------------------

/// Notification about a zone or edge request after a `responses` message, a
/// lease expiry or removal.
struct RequestUpdate {
  std::string requestId;
  RequestType requestType = RequestType::Access;
  std::optional<RequestStatus> status;  ///< std::nullopt when removed
  bool removed = false;
  std::optional<std::string> leaseExpiry;
  std::string reason;  ///< e.g. "REJECTED", "REVOKED before use", "lease expired"
};

enum class ZoneActionPhase { Entry, During, Exit };

}  // namespace vda5050
