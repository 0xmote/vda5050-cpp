// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// Plain data types for all eight VDA 5050 3.0.1 topics:
//   order, instantActions, responses, zoneSet   (fleet control -> mobile robot)
//   state, visualization, connection, factsheet (mobile robot -> fleet control)
//
// Field names follow the JSON schemas of release 3.0.1 one to one. Fields that
// are optional in the schema are std::optional. Values of type "any JSON" (e.g.
// actionParameter.value) are nlohmann::json.
#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "vda5050/enums.hpp"

namespace vda5050 {

using Json = nlohmann::json;

/// Protocol header shared by every message (section 7.2).
struct Header {
  std::uint32_t headerId = 0;
  std::string timestamp;  ///< ISO 8601 UTC, "YYYY-MM-DDTHH:mm:ss.fffZ"
  std::string version;    ///< "[Major].[Minor].[Patch]"
  std::string manufacturer;
  std::string serialNumber;
};

// ----------------------------------------------------------------------------
// order / instantActions
// ----------------------------------------------------------------------------

struct ActionParameter {
  std::string key;
  Json value;  ///< array, boolean, number, integer, string or object
};

struct Action {
  std::string actionType;
  std::string actionId;
  std::optional<std::string> actionDescriptor;
  BlockingType blockingType = BlockingType::None;
  std::optional<std::vector<ActionParameter>> actionParameters;
  std::optional<bool> retriable;

  /// Returns the value of the parameter with the given key, if present.
  const Json* parameter(const std::string& key) const;
};

struct AllowedDeviationXY {
  double a = 0.0;  ///< semi-major axis [m]
  double b = 0.0;  ///< semi-minor axis [m]
  double theta = 0.0;
};

struct NodePosition {
  double x = 0.0;
  double y = 0.0;
  std::optional<double> theta;
  std::optional<AllowedDeviationXY> allowedDeviationXY;
  std::optional<double> allowedDeviationTheta;
  std::string mapId;
};

struct Node {
  std::string nodeId;
  std::uint32_t sequenceId = 0;
  std::optional<std::string> nodeDescriptor;
  bool released = true;
  std::optional<NodePosition> nodePosition;
  std::vector<Action> actions;
};

struct ControlPoint {
  double x = 0.0;
  double y = 0.0;
  std::optional<double> weight;
};

/// NURBS trajectory.
struct Trajectory {
  std::optional<std::uint32_t> degree;
  std::optional<std::vector<double>> knotVector;
  std::vector<ControlPoint> controlPoints;
};

struct Corridor {
  double leftWidth = 0.0;
  double rightWidth = 0.0;
  std::optional<CorridorReferencePoint> corridorReferencePoint;
  std::optional<bool> releaseRequired;
  std::optional<CorridorReleaseLossBehavior> releaseLossBehavior;
};

struct Edge {
  std::string edgeId;
  std::uint32_t sequenceId = 0;
  std::optional<std::string> edgeDescriptor;
  bool released = true;
  std::optional<double> maximumSpeed;
  std::optional<double> maximumMobileRobotHeight;
  std::optional<double> minimumLoadHandlingDeviceHeight;
  std::optional<double> orientation;
  std::optional<OrientationType> orientationType;
  std::optional<std::string> direction;
  std::optional<bool> reachOrientationBeforeEntering;
  std::optional<double> maximumRotationSpeed;
  std::optional<Trajectory> trajectory;
  std::optional<double> length;
  std::optional<Corridor> corridor;
  std::vector<Action> actions;
};

struct Order {
  Header header;
  std::string orderId;
  std::uint32_t orderUpdateId = 0;
  std::optional<std::string> orderDescription;
  std::vector<Node> nodes;
  std::vector<Edge> edges;
};

struct InstantActions {
  Header header;
  std::vector<Action> actions;  ///< blockingType is always NONE
};

// ----------------------------------------------------------------------------
// responses (new in 3.0)
// ----------------------------------------------------------------------------

struct Response {
  std::string requestId;
  GrantType grantType = GrantType::Granted;
  std::optional<std::string> leaseExpiry;  ///< ISO 8601 UTC
};

struct Responses {
  Header header;
  std::vector<Response> responses;
};

// ----------------------------------------------------------------------------
// zoneSet (new in 3.0)
// ----------------------------------------------------------------------------

struct Vertex {
  double x = 0.0;
  double y = 0.0;
};

/// Like Action, but without actionId (the mobile robot generates it).
struct ZoneAction {
  std::string actionType;
  std::optional<std::string> actionDescriptor;
  BlockingType blockingType = BlockingType::None;
  std::optional<std::vector<ActionParameter>> actionParameters;
  std::optional<bool> retriable;
};

struct Zone {
  std::string zoneId;
  ZoneType zoneType = ZoneType::Blocked;
  std::optional<std::string> zoneDescriptor;
  std::vector<Vertex> vertices;  ///< >= 3, counterclockwise
  std::optional<double> maximumSpeed;                       ///< SPEED_LIMIT
  std::optional<std::vector<ZoneAction>> entryActions;      ///< ACTION
  std::optional<std::vector<ZoneAction>> duringActions;     ///< ACTION
  std::optional<std::vector<ZoneAction>> exitActions;       ///< ACTION
  std::optional<ZoneReleaseLossBehavior> releaseLossBehavior;  ///< RELEASE
  std::optional<double> priorityFactor;                     ///< PRIORITY
  std::optional<double> penaltyFactor;                      ///< PENALTY
  std::optional<double> direction;                          ///< DIRECTED / BIDIRECTED
  std::optional<DirectedLimitation> directedLimitation;     ///< DIRECTED
  std::optional<BidirectedLimitation> bidirectedLimitation; ///< BIDIRECTED
};

struct ZoneSet {
  std::string mapId;
  std::string zoneSetId;
  std::optional<std::string> zoneSetDescriptor;
  std::vector<Zone> zones;
};

struct ZoneSetMessage {
  Header header;
  ZoneSet zoneSet;
};

// ----------------------------------------------------------------------------
// connection
// ----------------------------------------------------------------------------

struct Connection {
  Header header;
  ConnectionState connectionState = ConnectionState::Online;
};

// ----------------------------------------------------------------------------
// state
// ----------------------------------------------------------------------------

struct MapInfo {  ///< state.maps[]
  std::string mapId;
  std::string mapVersion;
  std::optional<std::string> mapDescriptor;
  MapStatus mapStatus = MapStatus::Disabled;
};

struct ZoneSetInfo {  ///< state.zoneSets[]
  std::string zoneSetId;
  std::string mapId;
  ZoneSetStatus zoneSetStatus = ZoneSetStatus::Disabled;
};

struct NodeStatePosition {
  double x = 0.0;
  double y = 0.0;
  std::optional<double> theta;
  std::string mapId;
};

struct NodeState {
  std::string nodeId;
  std::uint32_t sequenceId = 0;
  std::optional<std::string> nodeDescriptor;
  bool released = true;
  std::optional<NodeStatePosition> nodePosition;
};

struct EdgeState {
  std::string edgeId;
  std::uint32_t sequenceId = 0;
  std::optional<std::string> edgeDescriptor;
  bool released = true;
  std::optional<Trajectory> trajectory;
};

struct PlannedPath {
  Trajectory trajectory;
  std::optional<std::vector<std::string>> traversedNodes;
};

struct Waypoint {
  double x = 0.0;
  double y = 0.0;
  std::optional<double> theta;
  std::string eta;  ///< ISO 8601 timestamp
};

struct IntermediatePath {
  std::vector<Waypoint> polyline;
};

struct MobileRobotPosition {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
  std::string mapId;
  bool localized = false;
  std::optional<double> localizationScore;
  std::optional<double> deviationRange;
};

struct Velocity {
  std::optional<double> vx;
  std::optional<double> vy;
  std::optional<double> omega;
};

struct BoundingBoxReference {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  std::optional<double> theta;
};

struct LoadDimensions {
  double length = 0.0;
  double width = 0.0;
  std::optional<double> height;
};

struct Load {
  std::optional<std::string> loadId;
  std::optional<std::string> loadType;
  std::optional<std::string> loadPosition;
  std::optional<BoundingBoxReference> boundingBoxReference;
  std::optional<LoadDimensions> loadDimensions;
  std::optional<double> weight;
};

struct ZoneRequest {
  std::string requestId;
  RequestType requestType = RequestType::Access;  ///< ACCESS or REPLANNING
  std::string zoneId;
  std::string zoneSetId;
  RequestStatus requestStatus = RequestStatus::Requested;
  std::optional<Trajectory> trajectory;
};

struct EdgeRequest {
  std::string requestId;
  RequestType requestType = RequestType::Corridor;  ///< always CORRIDOR
  std::string edgeId;
  std::uint32_t sequenceId = 0;
  RequestStatus requestStatus = RequestStatus::Requested;
};

struct ActionState {
  std::string actionId;
  std::optional<std::string> actionType;
  std::optional<std::string> actionDescriptor;
  ActionStatus actionStatus = ActionStatus::Waiting;
  std::optional<std::string> actionResult;
};

struct PowerSupply {
  double stateOfCharge = 0.0;  ///< [0..100] %
  std::optional<double> batteryVoltage;
  std::optional<double> batteryCurrent;
  std::optional<std::int64_t> batteryHealth;  ///< [0..100] %
  bool charging = false;
  std::optional<std::uint32_t> range;  ///< [m]
};

struct ErrorReference {
  std::string referenceKey;
  std::string referenceValue;
};

struct Translation {
  std::string translationKey;  ///< ISO 639-1 language code
  std::string translationValue;
};

struct Error {
  std::string errorType;
  std::optional<std::vector<ErrorReference>> errorReferences;
  std::optional<std::string> errorDescription;
  std::optional<std::vector<Translation>> errorDescriptionTranslations;
  std::optional<std::string> errorHint;
  std::optional<std::vector<Translation>> errorHintTranslations;
  ErrorLevel errorLevel = ErrorLevel::Warning;
};

struct InfoReference {
  std::string referenceKey;
  std::string referenceValue;
};

struct Info {
  std::string infoType;
  std::optional<std::vector<InfoReference>> infoReferences;
  std::optional<std::string> infoDescriptor;
  InfoLevel infoLevel = InfoLevel::Info;
};

struct SafetyState {
  EStop activeEmergencyStop = EStop::None;
  bool fieldViolation = false;
};

struct State {
  Header header;
  std::optional<std::vector<MapInfo>> maps;
  std::optional<std::vector<ZoneSetInfo>> zoneSets;
  std::string orderId;
  std::uint32_t orderUpdateId = 0;
  std::string lastNodeId;
  std::uint32_t lastNodeSequenceId = 0;
  std::vector<NodeState> nodeStates;
  std::vector<EdgeState> edgeStates;
  std::optional<PlannedPath> plannedPath;
  std::optional<IntermediatePath> intermediatePath;
  std::optional<MobileRobotPosition> mobileRobotPosition;
  std::optional<Velocity> velocity;
  std::optional<std::vector<Load>> loads;
  bool driving = false;
  std::optional<bool> paused;
  std::optional<bool> newBaseRequest;
  std::optional<std::vector<ZoneRequest>> zoneRequests;
  std::optional<std::vector<EdgeRequest>> edgeRequests;
  std::optional<double> distanceSinceLastNode;
  std::vector<ActionState> actionStates;
  std::vector<ActionState> instantActionStates;
  std::optional<std::vector<ActionState>> zoneActionStates;
  PowerSupply powerSupply;
  OperatingMode operatingMode = OperatingMode::Automatic;
  std::vector<Error> errors;
  std::optional<std::vector<Info>> information;
  SafetyState safetyState;
};

// ----------------------------------------------------------------------------
// visualization
// ----------------------------------------------------------------------------

struct Visualization {
  Header header;
  std::uint32_t referenceStateHeaderId = 0;
  std::optional<PlannedPath> plannedPath;
  std::optional<IntermediatePath> intermediatePath;
  std::optional<MobileRobotPosition> mobileRobotPosition;
  std::optional<Velocity> velocity;
};

// ----------------------------------------------------------------------------
// factsheet
// ----------------------------------------------------------------------------

struct TypeSpecification {
  std::string seriesName;
  std::optional<std::string> seriesDescription;
  std::string mobileRobotKinematics;  ///< extensible enum, e.g. "DIFFERENTIAL"
  std::string mobileRobotClass;       ///< extensible enum, e.g. "CARRIER"
  double maximumLoadMass = 0.0;
  std::vector<std::string> localizationTypes;
  std::vector<std::string> navigationTypes;
  std::optional<std::vector<ZoneType>> supportedZones;
};

struct PhysicalParameters {
  double minimumSpeed = 0.0;
  double maximumSpeed = 0.0;
  std::optional<double> minimumAngularSpeed;
  std::optional<double> maximumAngularSpeed;
  double maximumAcceleration = 0.0;
  double maximumDeceleration = 0.0;
  double minimumHeight = 0.0;
  double maximumHeight = 0.0;
  double width = 0.0;
  double length = 0.0;
};

struct MaximumStringLengths {
  std::optional<std::uint32_t> maximumMessageLength;
  std::optional<std::uint32_t> maximumTopicSerialLength;
  std::optional<std::uint32_t> maximumTopicElementLength;
  std::optional<std::uint32_t> maximumIdLength;
  std::optional<bool> idNumericalOnly;
  std::optional<std::uint32_t> maximumLoadIdLength;
};

/// protocolLimits.maximumArrayLengths. JSON keys contain dots, e.g. "order.nodes".
struct MaximumArrayLengths {
  std::optional<std::uint32_t> orderNodes;                  ///< "order.nodes"
  std::optional<std::uint32_t> orderEdges;                  ///< "order.edges"
  std::optional<std::uint32_t> nodeActions;                 ///< "node.actions"
  std::optional<std::uint32_t> edgeActions;                 ///< "edge.actions"
  std::optional<std::uint32_t> actionActionParameters;      ///< "action.actionParameters"
  std::optional<std::uint32_t> instantActions;              ///< "instantActions"
  std::optional<std::uint32_t> trajectoryKnotVector;        ///< "trajectory.knotVector"
  std::optional<std::uint32_t> trajectoryControlPoints;     ///< "trajectory.controlPoints"
  std::optional<std::uint32_t> zoneSetZones;                ///< "zoneSet.zones"
  std::optional<std::uint32_t> stateNodeStates;             ///< "state.nodeStates"
  std::optional<std::uint32_t> stateEdgeStates;             ///< "state.edgeStates"
  std::optional<std::uint32_t> stateLoads;                  ///< "state.loads"
  std::optional<std::uint32_t> stateActionStates;           ///< "state.actionStates"
  std::optional<std::uint32_t> stateInstantActionStates;    ///< "state.instantActionStates"
  std::optional<std::uint32_t> stateZoneActionStates;       ///< "state.zoneActionStates"
  std::optional<std::uint32_t> stateErrors;                 ///< "state.errors"
  std::optional<std::uint32_t> stateInformation;            ///< "state.information"
  std::optional<std::uint32_t> errorErrorReferences;        ///< "error.errorReferences"
  std::optional<std::uint32_t> informationInfoReferences;   ///< "information.infoReferences"
};

struct Timing {
  double minimumOrderInterval = 0.0;  ///< [s]
  double minimumStateInterval = 0.0;  ///< [s]
  std::optional<double> defaultStateInterval;
  std::optional<double> visualizationInterval;
};

struct ProtocolLimits {
  MaximumStringLengths maximumStringLengths;
  MaximumArrayLengths maximumArrayLengths;
  Timing timing;
};

struct OptionalParameter {
  std::string parameter;  ///< e.g. "order.nodes.nodePosition.allowedDeviationTheta"
  OptionalParameterSupport support = OptionalParameterSupport::Supported;
  std::optional<std::string> description;
};

struct ActionParameterDefinition {
  std::string key;
  ValueDataType valueDataType = ValueDataType::String;
  std::optional<std::string> description;
  std::optional<bool> isOptional;
};

struct MobileRobotAction {
  std::string actionType;
  std::optional<std::string> actionDescription;
  std::vector<ActionScope> actionScopes;
  std::optional<std::vector<ActionParameterDefinition>> actionParameters;
  std::optional<std::string> actionResult;
  std::optional<std::vector<BlockingType>> blockingTypes;
  bool pauseAllowed = false;
  bool cancelAllowed = true;
};

struct ProtocolFeatures {
  std::vector<OptionalParameter> optionalParameters;
  std::vector<MobileRobotAction> mobileRobotActions;
};

struct WheelPosition {
  double x = 0.0;
  double y = 0.0;
  std::optional<double> theta;
};

struct WheelDefinition {
  std::string type;  ///< extensible enum, e.g. "DRIVE", "CASTER"
  bool isActiveDriven = false;
  bool isActiveSteered = false;
  WheelPosition position;
  double diameter = 0.0;
  double width = 0.0;
  std::optional<double> centerDisplacement;
  std::optional<std::string> constraints;
};

struct Envelope2d {
  std::string envelope2dId;
  std::vector<Vertex> vertices;
  std::optional<std::string> description;
};

struct Envelope3d {
  std::string envelope3dId;
  std::string format;
  std::optional<Json> data;
  std::optional<std::string> url;
  std::optional<std::string> description;
};

struct MobileRobotGeometry {
  std::optional<std::vector<WheelDefinition>> wheelDefinitions;
  std::optional<std::vector<Envelope2d>> envelopes2d;
  std::optional<std::vector<Envelope3d>> envelopes3d;
};

struct LoadSet {
  std::string setName;
  std::string loadType;
  std::optional<std::vector<std::string>> loadPositions;
  std::optional<BoundingBoxReference> boundingBoxReference;
  std::optional<LoadDimensions> loadDimensions;
  std::optional<double> maximumWeight;
  std::optional<double> minimumLoadhandlingHeight;
  std::optional<double> maximumLoadhandlingHeight;
  std::optional<double> minimumLoadhandlingDepth;
  std::optional<double> maximumLoadhandlingDepth;
  std::optional<double> minimumLoadhandlingTilt;
  std::optional<double> maximumLoadhandlingTilt;
  std::optional<double> maximumSpeed;
  std::optional<double> maximumAcceleration;
  std::optional<double> maximumDeceleration;
  std::optional<double> pickTime;
  std::optional<double> dropTime;
  std::optional<std::string> description;
};

struct LoadSpecification {
  std::optional<std::vector<std::string>> loadPositions;
  std::optional<std::vector<LoadSet>> loadSets;
};

struct VersionInfo {
  std::string key;
  std::string value;
};

struct NetworkConfiguration {
  std::optional<std::vector<std::string>> dnsServers;
  std::optional<std::vector<std::string>> ntpServers;
  std::optional<std::string> localIpAddress;
  std::optional<std::string> netmask;
  std::optional<std::string> defaultGateway;
};

struct BatteryCharging {
  std::optional<double> criticalLowChargingLevel;
  std::optional<double> minimumDesiredChargingLevel;
  std::optional<double> maximumDesiredChargingLevel;
  std::optional<std::uint32_t> minimumChargingTime;
};

struct MobileRobotConfiguration {
  std::optional<std::vector<VersionInfo>> versions;
  std::optional<NetworkConfiguration> network;
  std::optional<BatteryCharging> batteryCharging;
};

struct Factsheet {
  Header header;
  TypeSpecification typeSpecification;
  PhysicalParameters physicalParameters;
  ProtocolLimits protocolLimits;
  ProtocolFeatures protocolFeatures;
  MobileRobotGeometry mobileRobotGeometry;
  LoadSpecification loadSpecification;
  std::optional<MobileRobotConfiguration> mobileRobotConfiguration;
};

}  // namespace vda5050
