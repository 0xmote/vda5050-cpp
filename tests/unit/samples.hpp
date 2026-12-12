// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// Sample messages with every field populated ("full") and with only the
// required fields ("minimal"). Used by the round-trip tests and by the schema
// validation test (tests/schema).
#pragma once

#include "vda5050/vda5050.hpp"

namespace vda5050::samples {

inline Header header(std::uint32_t id = 7) {
  return Header{id, "2026-12-12T10:00:00.123Z", "3.0.1", "ExampleCo", "robot_01"};
}

inline Trajectory trajectory() {
  Trajectory t;
  t.degree = 2;
  t.knotVector = std::vector<double>{0.0, 0.0, 0.0, 1.0, 1.0, 1.0};
  t.controlPoints = {ControlPoint{0.0, 0.0, 1.0}, ControlPoint{1.0, 1.0, 0.5},
                     ControlPoint{2.0, 0.0, std::nullopt}};
  return t;
}

inline Action action(const std::string& id, BlockingType bt = BlockingType::Hard) {
  Action a;
  a.actionType = "pick";
  a.actionId = id;
  a.actionDescriptor = "pick pallet";
  a.blockingType = bt;
  a.actionParameters = std::vector<ActionParameter>{
      {"stationType", "floor"}, {"height", 0.25}, {"count", 2}, {"flag", true},
      {"list", Json::array({"a", "b"})}, {"obj", Json{{"k", 1}}}};
  a.retriable = true;
  return a;
}

inline Order full_order() {
  Order o;
  o.header = header();
  o.orderId = "order-1";
  o.orderUpdateId = 3;
  o.orderDescription = "full sample";
  Node n0;
  n0.nodeId = "n0";
  n0.sequenceId = 0;
  n0.nodeDescriptor = "start";
  n0.released = true;
  n0.nodePosition = NodePosition{1.0, 2.0, 0.5, AllowedDeviationXY{0.5, 0.25, 0.1}, 0.2, "map1"};
  n0.actions = {action("a0")};
  Node n1 = n0;
  n1.nodeId = "n1";
  n1.sequenceId = 2;
  n1.released = false;
  n1.actions = {};
  Edge e;
  e.edgeId = "e1";
  e.sequenceId = 1;
  e.edgeDescriptor = "aisle";
  e.released = false;
  e.maximumSpeed = 1.5;
  e.maximumMobileRobotHeight = 2.0;
  e.minimumLoadHandlingDeviceHeight = 0.1;
  e.orientation = 3.14;
  e.orientationType = OrientationType::Tangential;
  e.direction = "left";
  e.reachOrientationBeforeEntering = true;
  e.maximumRotationSpeed = 0.5;
  e.trajectory = trajectory();
  e.length = 3.5;
  e.corridor = Corridor{0.5, 0.75, CorridorReferencePoint::Contour, true,
                        CorridorReleaseLossBehavior::Return};
  e.actions = {action("a1", BlockingType::None)};
  o.nodes = {n0, n1};
  o.edges = {e};
  return o;
}

inline Order minimal_order() {
  Order o;
  o.header = header(0);
  o.orderId = "o";
  o.orderUpdateId = 0;
  Node n;
  n.nodeId = "n0";
  n.sequenceId = 0;
  n.released = true;
  o.nodes = {n};
  return o;
}

inline InstantActions full_instant_actions() {
  InstantActions m;
  m.header = header();
  m.actions = {action("i1", BlockingType::None)};
  m.actions[0].actionType = "startPause";
  return m;
}

inline Responses full_responses() {
  Responses r;
  r.header = header();
  r.responses = {Response{"req-1", GrantType::Granted, "2026-12-12T10:05:00.000Z"},
                 Response{"req-2", GrantType::Rejected, std::nullopt}};
  return r;
}

inline ZoneSetMessage full_zone_set() {
  ZoneSetMessage m;
  m.header = header();
  m.zoneSet.mapId = "map1";
  m.zoneSet.zoneSetId = "zs1";
  m.zoneSet.zoneSetDescriptor = "hall";
  const std::vector<Vertex> square{{0, 0}, {1, 0}, {1, 1}, {0, 1}};
  auto zone = [&](const std::string& id, ZoneType t) {
    Zone z;
    z.zoneId = id;
    z.zoneType = t;
    z.zoneDescriptor = id;
    z.vertices = square;
    return z;
  };
  Zone blocked = zone("blocked", ZoneType::Blocked);
  Zone line = zone("line", ZoneType::LineGuided);
  Zone release = zone("release", ZoneType::Release);
  release.releaseLossBehavior = ZoneReleaseLossBehavior::Evacuate;
  Zone coord = zone("coord", ZoneType::CoordinatedReplanning);
  Zone speed = zone("speed", ZoneType::SpeedLimit);
  speed.maximumSpeed = 0.5;
  Zone act = zone("act", ZoneType::Action);
  ZoneAction za{"beep", "horn", BlockingType::None,
                std::vector<ActionParameter>{{"duration", 2}}, false};
  act.entryActions = std::vector<ZoneAction>{za};
  act.duringActions = std::vector<ZoneAction>{};
  act.exitActions = std::vector<ZoneAction>{za};
  Zone prio = zone("prio", ZoneType::Priority);
  prio.priorityFactor = 0.3;
  Zone pen = zone("pen", ZoneType::Penalty);
  pen.penaltyFactor = 0.7;
  Zone dir = zone("dir", ZoneType::Directed);
  dir.direction = 1.57;
  dir.directedLimitation = DirectedLimitation::Strict;
  Zone bidir = zone("bidir", ZoneType::Bidirected);
  bidir.direction = 0.0;
  bidir.bidirectedLimitation = BidirectedLimitation::Restricted;
  m.zoneSet.zones = {blocked, line, release, coord, speed, act, prio, pen, dir, bidir};
  return m;
}

inline Connection connection(ConnectionState s = ConnectionState::Online) {
  return Connection{header(), s};
}

inline State full_state() {
  State s;
  s.header = header();
  s.maps = std::vector<MapInfo>{{"map1", "1.0", "ground floor", MapStatus::Enabled}};
  s.zoneSets = std::vector<ZoneSetInfo>{{"zs1", "map1", ZoneSetStatus::Enabled}};
  s.orderId = "order-1";
  s.orderUpdateId = 2;
  s.lastNodeId = "n0";
  s.lastNodeSequenceId = 0;
  s.nodeStates = {NodeState{"n1", 2, "next", true, NodeStatePosition{1, 2, 0.1, "map1"}}};
  s.edgeStates = {EdgeState{"e1", 1, "aisle", true, trajectory()}};
  s.plannedPath = PlannedPath{trajectory(), std::vector<std::string>{"n1"}};
  s.intermediatePath =
      IntermediatePath{{Waypoint{0.5, 0.5, 0.0, "2026-12-12T10:00:01.000Z"},
                        Waypoint{1.0, 1.0, std::nullopt, "2026-12-12T10:00:02.000Z"}}};
  s.mobileRobotPosition = MobileRobotPosition{0.1, 0.2, -1.0, "map1", true, 0.9, 0.05};
  s.velocity = Velocity{0.5, 0.0, 0.1};
  s.loads = std::vector<Load>{Load{"L1", "EPAL", "front", BoundingBoxReference{0, 0, 0.1, 0.0},
                                   LoadDimensions{1.2, 0.8, 1.0}, 250.0}};
  s.driving = true;
  s.paused = false;
  s.newBaseRequest = false;
  s.zoneRequests = std::vector<ZoneRequest>{
      {"req-1", RequestType::Replanning, "coord", "zs1", RequestStatus::Requested, trajectory()}};
  s.edgeRequests =
      std::vector<EdgeRequest>{{"req-2", RequestType::Corridor, "e1", 1, RequestStatus::Granted}};
  s.distanceSinceLastNode = 0.4;
  s.actionStates = {ActionState{"a1", "pick", "pick pallet", ActionStatus::Running, "ok"}};
  s.instantActionStates = {ActionState{"i1", "startPause", std::nullopt, ActionStatus::Finished, {}}};
  s.zoneActionStates = std::vector<ActionState>{
      ActionState{"z1", "beep", std::nullopt, ActionStatus::Waiting, std::nullopt}};
  s.powerSupply = PowerSupply{80.5, 48.0, -3.0, 95, false, 1200};
  s.operatingMode = OperatingMode::Automatic;
  Error err;
  err.errorType = "NO_ROUTE_TO_TARGET";
  err.errorReferences = std::vector<ErrorReference>{{"orderId", "order-1"}};
  err.errorDescription = "no route";
  err.errorDescriptionTranslations = std::vector<Translation>{{"ko", "경로 없음"}};
  err.errorHint = "check map";
  err.errorHintTranslations = std::vector<Translation>{{"de", "Karte pruefen"}};
  err.errorLevel = ErrorLevel::Warning;
  s.errors = {err};
  s.information = std::vector<Info>{
      Info{"battery", std::vector<InfoReference>{{"cell", "3"}}, "ok", InfoLevel::Debug}};
  s.safetyState = SafetyState{EStop::None, false};
  return s;
}

inline State minimal_state() {
  State s;
  s.header = header(0);
  return s;
}

inline Visualization full_visualization() {
  Visualization v;
  v.header = header();
  v.referenceStateHeaderId = 6;
  State s = full_state();
  v.plannedPath = s.plannedPath;
  v.intermediatePath = s.intermediatePath;
  v.mobileRobotPosition = s.mobileRobotPosition;
  v.velocity = s.velocity;
  return v;
}

inline Factsheet full_factsheet() {
  Factsheet f;
  f.header = header();
  f.typeSpecification = TypeSpecification{
      "Series A",   "sample series", "DIFFERENTIAL", "CARRIER", 500.0, {"NATURAL", "REFLECTOR"},
      {"AUTONOMOUS"}, std::vector<ZoneType>{ZoneType::Blocked, ZoneType::Release}};
  f.physicalParameters = PhysicalParameters{0.01, 2.0, 0.0, 1.0, 1.0, 1.5, 0.3, 2.0, 0.8, 1.2};
  auto& sl = f.protocolLimits.maximumStringLengths;
  sl.maximumMessageLength = 100000;
  sl.maximumTopicSerialLength = 32;
  sl.maximumTopicElementLength = 32;
  sl.maximumIdLength = 64;
  sl.idNumericalOnly = false;
  sl.maximumLoadIdLength = 16;
  auto& al = f.protocolLimits.maximumArrayLengths;
  al.orderNodes = 100;
  al.orderEdges = 99;
  al.nodeActions = 5;
  al.edgeActions = 5;
  al.actionActionParameters = 10;
  al.instantActions = 10;
  al.trajectoryKnotVector = 20;
  al.trajectoryControlPoints = 17;
  al.zoneSetZones = 50;
  al.stateNodeStates = 100;
  al.stateEdgeStates = 99;
  al.stateLoads = 2;
  al.stateActionStates = 500;
  al.stateInstantActionStates = 200;
  al.stateZoneActionStates = 200;
  al.stateErrors = 20;
  al.stateInformation = 20;
  al.errorErrorReferences = 5;
  al.informationInfoReferences = 5;
  f.protocolLimits.timing = Timing{0.5, 0.1, 10.0, 0.2};
  f.protocolFeatures.optionalParameters = {
      OptionalParameter{"order.edges.trajectory", OptionalParameterSupport::Supported, "NURBS"}};
  MobileRobotAction a;
  a.actionType = "pick";
  a.actionDescription = "pick a load";
  a.actionScopes = {ActionScope::Node, ActionScope::Edge};
  a.actionParameters = std::vector<ActionParameterDefinition>{
      {"stationType", ValueDataType::String, "station", true},
      {"height", ValueDataType::Number, std::nullopt, false}};
  a.actionResult = "RFID";
  a.blockingTypes = std::vector<BlockingType>{BlockingType::Hard, BlockingType::Soft};
  a.pauseAllowed = true;
  a.cancelAllowed = false;
  f.protocolFeatures.mobileRobotActions = {a};
  f.mobileRobotGeometry.wheelDefinitions = std::vector<WheelDefinition>{
      WheelDefinition{"DRIVE", true, false, WheelPosition{0.5, 0.3, 0.0}, 0.2, 0.05, 0.0, "none"}};
  f.mobileRobotGeometry.envelopes2d =
      std::vector<Envelope2d>{Envelope2d{"base", {{0, 0}, {1, 0}, {1, 1}}, "footprint"}};
  f.mobileRobotGeometry.envelopes3d = std::vector<Envelope3d>{
      Envelope3d{"body", "DXF", Json{{"k", "v"}}, "https://example.com/body.dxf", "body"}};
  LoadSet ls;
  ls.setName = "EPAL";
  ls.loadType = "EPAL";
  ls.loadPositions = std::vector<std::string>{"front"};
  ls.boundingBoxReference = BoundingBoxReference{0, 0, 0, 0};
  ls.loadDimensions = LoadDimensions{1.2, 0.8, 1.0};
  ls.maximumWeight = 1000;
  ls.minimumLoadhandlingHeight = 0.0;
  ls.maximumLoadhandlingHeight = 1.0;
  ls.minimumLoadhandlingDepth = 0.0;
  ls.maximumLoadhandlingDepth = 1.0;
  ls.minimumLoadhandlingTilt = -0.1;
  ls.maximumLoadhandlingTilt = 0.1;
  ls.maximumSpeed = 1.0;
  ls.maximumAcceleration = 0.5;
  ls.maximumDeceleration = 0.5;
  ls.pickTime = 10;
  ls.dropTime = 8;
  ls.description = "euro pallet";
  f.loadSpecification.loadPositions = std::vector<std::string>{"front"};
  f.loadSpecification.loadSets = std::vector<LoadSet>{ls};
  MobileRobotConfiguration c;
  c.versions = std::vector<VersionInfo>{{"firmware", "1.2.3"}};
  c.network = NetworkConfiguration{std::vector<std::string>{"10.0.0.1"},
                                   std::vector<std::string>{"10.0.0.2"}, "10.0.0.10",
                                   "255.255.255.0", "10.0.0.1"};
  c.batteryCharging = BatteryCharging{10.0, 30.0, 90.0, 600};
  f.mobileRobotConfiguration = c;
  return f;
}

inline Factsheet minimal_factsheet() {
  Factsheet f;
  f.header = header(0);
  f.typeSpecification.seriesName = "S";
  f.typeSpecification.mobileRobotKinematics = "OMNI";
  f.typeSpecification.mobileRobotClass = "FORKLIFT";
  return f;
}

}  // namespace vda5050::samples
