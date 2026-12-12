// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// vda5050::Vehicle - the mobile robot side of VDA 5050 3.0.1.
//
//   MQTT (order, instantActions, zoneSet, responses)
//        |
//        v
//   +-----------+   navigate/pause/resume/cancel   +------------------+
//   |  Vehicle  | -------------------------------> | NavigationDriver |
//   |           | <------------------------------- |   (robot code)   |
//   |           |   node_reached / navigation_*    +------------------+
//   |           |   on_start/on_pause/on_cancel    +------------------+
//   |           | -------------------------------> | ActionDefinition |
//   |           | <------------------------------- |   handlers       |
//   |           |   ActionReporter                 +------------------+
//   |           |   status()                       +------------------+
//   |           | -------------------------------> | StatusProvider   |
//   +-----------+                                  +------------------+
//        |
//        v
//   MQTT (state, connection, factsheet, visualization)
//
// All protocol state lives on one worker thread. Public methods are thread-safe
// and only enqueue events.
#pragma once

#include <chrono>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "vda5050/messages.hpp"
#include "vda5050/robot_interfaces.hpp"
#include "vda5050/topics.hpp"
#include "vda5050/transport.hpp"

namespace vda5050 {

enum class Threading {
  Internal,  ///< Vehicle owns a worker thread (default)
  External   ///< caller drives the Vehicle by calling spin_some() (e.g. from a ROS 2 timer)
};

struct VehicleConfig {
  std::string interfaceName = "vda5050";
  std::string manufacturer;
  std::string serialNumber;
  std::string protocolVersion = std::string(kProtocolVersion);

  /// Periodic state message. The specification requires at least every 30 s.
  std::chrono::milliseconds stateInterval{10000};
  /// Minimum gap between two state messages (factsheet timing.minimumStateInterval).
  std::chrono::milliseconds minimumStateInterval{0};
  /// visualization topic period; 0 disables the topic.
  std::chrono::milliseconds visualizationInterval{0};
  /// How often StatusProvider::status() is polled for event-relevant changes.
  std::chrono::milliseconds statusPollInterval{200};
  /// How long DUPLICATE_ZONE_SET is reported ("reasonable amount of time").
  std::chrono::milliseconds duplicateZoneSetErrorDuration{30000};

  /// INSTANT_ACTION_STATES_FULL / ZONE_ACTION_STATES_FULL (URGENT) above this size.
  std::size_t maxInstantActionStates = 200;
  std::size_t maxZoneActionStates = 200;

  /// Start-node check when the node has no (or a zero) allowedDeviationXY [m].
  double defaultNodeTolerance = 0.25;
  /// Start-node orientation check when the node has theta but no allowedDeviationTheta [rad].
  double defaultThetaTolerance = 0.35;

  /// Supported optional order parameters (factsheet protocolFeatures.optionalParameters).
  /// Orders that use an optional field not listed here are rejected with
  /// UNSUPPORTED_PARAMETER (section 7.1.1). Descriptor fields are always accepted.
  std::vector<OptionalParameter> optionalParameters;

  /// Factsheet template. header, protocolFeatures and timing are filled in by
  /// the Vehicle; typeSpecification.supportedZones enables zone handling.
  Factsheet factsheet;

  /// Built-in startHibernation/stopHibernation instant actions.
  bool enableHibernation = false;

  Threading threading = Threading::Internal;

  /// Optional log sink (called from the worker thread).
  std::function<void(const std::string&)> logger;
};

class Vehicle {
 public:
  Vehicle(VehicleConfig config, std::shared_ptr<MqttTransport> transport,
          std::shared_ptr<NavigationDriver> driver, std::shared_ptr<StatusProvider> status);
  ~Vehicle();
  Vehicle(const Vehicle&) = delete;
  Vehicle& operator=(const Vehicle&) = delete;

  // ---- setup (before start) -------------------------------------------------
  void register_action(ActionDefinition definition);
  void set_request_callback(std::function<void(const RequestUpdate&)> callback);
  /// Called with all stored zone sets and their status whenever they change.
  void set_zone_sets_callback(
      std::function<void(const std::vector<std::pair<ZoneSet, ZoneSetStatus>>&)> callback);

  // ---- lifecycle --------------------------------------------------------------
  /// Connect (last will CONNECTION_BROKEN), subscribe, publish ONLINE, factsheet
  /// and the first state. Throws if the broker is unreachable.
  void start();
  /// Publish OFFLINE, disconnect gracefully, stop the worker.
  void stop();
  /// External threading only: process queued events and timers, then return.
  void spin_some();

  // ---- reports from the robot (thread-safe) -------------------------------------
  void node_reached(std::uint32_t sequenceId);
  /// Node cannot be reached: NODE_UNREACHABLE (CRITICAL), no further driving.
  void navigation_failed(std::uint32_t sequenceId, std::string reason = {});
  /// Acknowledges NavigationDriver::cancel(): the robot stands still.
  void navigation_stopped();
  /// Hardware pause button (linked state `paused`).
  void set_hardware_paused(bool paused);
  /// Tell the Vehicle that StatusProvider values changed (publishes state soon).
  void status_changed();
  void set_new_base_request(bool request);
  /// Robot-side error, kept until clear_error(errorType).
  void set_error(Error error);
  void clear_error(const std::string& errorType);
  /// Release waitForTrigger actions whose triggerType contains `type` ("LOCAL" = button).
  void local_trigger(const std::string& type = "LOCAL");

  // ---- requests (zones / corridors, sections 6.4.3, 6.6.10, 6.9) -----------------
  std::string request_zone_access(const std::string& zoneSetId, const std::string& zoneId);
  std::string request_zone_replanning(const std::string& zoneSetId, const std::string& zoneId,
                                      Trajectory trajectory);
  std::string request_corridor(const std::string& edgeId, std::uint32_t sequenceId);
  /// The robot started the granted operation (entered the zone / left the trajectory).
  void request_in_use(const std::string& requestId);
  /// The operation is complete; remove the request from the state.
  void release_request(const std::string& requestId);
  /// Run the actions of an ACTION zone (reported in zoneActionStates).
  void execute_zone_actions(const std::string& zoneSetId, const std::string& zoneId,
                            ZoneActionPhase phase);

  // ---- inspection ---------------------------------------------------------------
  /// Copy of the last state (as published or about to be published).
  State state_snapshot() const;
  Factsheet factsheet() const;
  void publish_state_now();
  const TopicLayout& topics() const;

 private:
  std::shared_ptr<detail::VehicleCore> core_;
};

}  // namespace vda5050
