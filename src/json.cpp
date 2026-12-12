// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
#include "vda5050/json.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <type_traits>

namespace vda5050 {

const Json* Action::parameter(const std::string& key) const {
  if (!actionParameters) return nullptr;
  for (const auto& p : *actionParameters) {
    if (p.key == key) return &p.value;
  }
  return nullptr;
}

namespace {

// The schemas use 3.1416 as the bound for angles in [-Pi, Pi].
constexpr double kPiBound = 3.1416;

[[noreturn]] void fail(const std::string& detail) { throw ParseError("", detail); }

ParseError prefixed(const std::string& key, const ParseError& e) {
  if (e.path().empty()) return ParseError(key, e.detail());
  if (e.path().front() == '[') return ParseError(key + e.path(), e.detail());
  return ParseError(key + "." + e.path(), e.detail());
}

// ---- readers ---------------------------------------------------------------

void read(const Json& j, std::string& v) {
  if (!j.is_string()) fail("expected string");
  v = j.get<std::string>();
}

void read(const Json& j, bool& v) {
  if (!j.is_boolean()) fail("expected boolean");
  v = j.get<bool>();
}

void read(const Json& j, double& v) {
  if (!j.is_number()) fail("expected number");
  v = j.get<double>();
  if (!std::isfinite(v)) fail("NaN/infinity is not allowed");
}

template <class I>
void read_integer(const Json& j, I& v) {
  if (j.is_number_unsigned()) {
    const auto u = j.get<std::uint64_t>();
    if (u > static_cast<std::uint64_t>(std::numeric_limits<I>::max())) fail("integer out of range");
    v = static_cast<I>(u);
    return;
  }
  if (j.is_number_integer()) {
    const auto s = j.get<std::int64_t>();
    if (std::is_unsigned_v<I> && s < 0) fail("expected non-negative integer");
    v = static_cast<I>(s);
    return;
  }
  if (j.is_number_float()) {
    // JSON Schema treats 3.0 as an integer.
    const double d = j.get<double>();
    if (!std::isfinite(d) || std::floor(d) != d) fail("expected integer");
    if (d < static_cast<double>(std::numeric_limits<I>::lowest()) ||
        d > static_cast<double>(std::numeric_limits<I>::max())) {
      fail("integer out of range");
    }
    v = static_cast<I>(d);
    return;
  }
  fail("expected integer");
}

void read(const Json& j, std::uint32_t& v) { read_integer(j, v); }
void read(const Json& j, std::int64_t& v) { read_integer(j, v); }

void read(const Json& j, Json& v) { v = j; }

template <class T>
std::enable_if_t<std::is_enum_v<T>> read(const Json& j, T& v) {
  from_json(j, v);
}

template <class T>
std::enable_if_t<std::is_class_v<T>> read(const Json& j, T& v);

template <class T>
void read(const Json& j, std::vector<T>& v) {
  if (!j.is_array()) fail("expected array");
  v.clear();
  v.reserve(j.size());
  for (std::size_t i = 0; i < j.size(); ++i) {
    T item{};
    try {
      read(j[i], item);
    } catch (const ParseError& e) {
      throw prefixed("[" + std::to_string(i) + "]", e);
    }
    v.push_back(std::move(item));
  }
}

template <class T>
std::enable_if_t<std::is_class_v<T>> read(const Json& j, T& v) {
  if (!j.is_object()) fail("expected object");
  from_json(j, v);
}

void require_object(const Json& j) {
  if (!j.is_object()) fail("expected object");
}

template <class T>
void req(const Json& j, const char* key, T& out) {
  auto it = j.find(key);
  if (it == j.end()) throw ParseError(key, "required field missing");
  try {
    read(*it, out);
  } catch (const ParseError& e) {
    throw prefixed(key, e);
  }
}

template <class T>
void opt(const Json& j, const char* key, std::optional<T>& out) {
  auto it = j.find(key);
  if (it == j.end()) {
    out.reset();
    return;
  }
  try {
    T value{};
    read(*it, value);
    out = std::move(value);
  } catch (const ParseError& e) {
    throw prefixed(key, e);
  }
}

void check_range(const char* key, double v, double lo, double hi) {
  if (v < lo || v > hi) {
    throw ParseError(key, "value " + std::to_string(v) + " outside [" + std::to_string(lo) + ", " +
                              std::to_string(hi) + "]");
  }
}
void check_range(const char* key, const std::optional<double>& v, double lo, double hi) {
  if (v) check_range(key, *v, lo, hi);
}
void check_min(const char* key, double v, double lo) {
  if (v < lo) throw ParseError(key, "value must be >= " + std::to_string(lo));
}
void check_min(const char* key, const std::optional<double>& v, double lo) {
  if (v) check_min(key, *v, lo);
}
constexpr double kInf = std::numeric_limits<double>::infinity();

// ---- writers ---------------------------------------------------------------

template <class T>
void put_opt(Json& j, const char* key, const std::optional<T>& v) {
  if (v) j[key] = *v;
}

void write_header(Json& j, const Header& h) {
  j["headerId"] = h.headerId;
  j["timestamp"] = h.timestamp;
  j["version"] = h.version;
  j["manufacturer"] = h.manufacturer;
  j["serialNumber"] = h.serialNumber;
}

void read_header(const Json& j, Header& h) {
  require_object(j);
  req(j, "headerId", h.headerId);
  req(j, "timestamp", h.timestamp);
  req(j, "version", h.version);
  req(j, "manufacturer", h.manufacturer);
  req(j, "serialNumber", h.serialNumber);
}

}  // namespace

// ---- enums -----------------------------------------------------------------

#define VDA5050_ENUM_JSON(E)                                                     \
  void to_json(Json& j, const E& value) { j = std::string(to_string(value)); }   \
  void from_json(const Json& j, E& value) {                                      \
    if (!j.is_string()) fail("expected string");                                 \
    auto parsed = enum_from_string<E>(j.get_ref<const std::string&>());          \
    if (!parsed) fail("unknown enum value '" + j.get<std::string>() + "'");      \
    value = *parsed;                                                             \
  }

VDA5050_ENUM_JSON(BlockingType)
VDA5050_ENUM_JSON(ActionStatus)
VDA5050_ENUM_JSON(OrientationType)
VDA5050_ENUM_JSON(CorridorReferencePoint)
VDA5050_ENUM_JSON(CorridorReleaseLossBehavior)
VDA5050_ENUM_JSON(ConnectionState)
VDA5050_ENUM_JSON(GrantType)
VDA5050_ENUM_JSON(OperatingMode)
VDA5050_ENUM_JSON(MapStatus)
VDA5050_ENUM_JSON(ZoneSetStatus)
VDA5050_ENUM_JSON(RequestType)
VDA5050_ENUM_JSON(RequestStatus)
VDA5050_ENUM_JSON(ErrorLevel)
VDA5050_ENUM_JSON(InfoLevel)
VDA5050_ENUM_JSON(EStop)
VDA5050_ENUM_JSON(ZoneType)
VDA5050_ENUM_JSON(ZoneReleaseLossBehavior)
VDA5050_ENUM_JSON(DirectedLimitation)
VDA5050_ENUM_JSON(BidirectedLimitation)
VDA5050_ENUM_JSON(ActionScope)
VDA5050_ENUM_JSON(ValueDataType)
VDA5050_ENUM_JSON(OptionalParameterSupport)
#undef VDA5050_ENUM_JSON

// ---- order -----------------------------------------------------------------

void to_json(Json& j, const ActionParameter& v) {
  j = Json::object();
  j["key"] = v.key;
  j["value"] = v.value;
}
void from_json(const Json& j, ActionParameter& v) {
  require_object(j);
  req(j, "key", v.key);
  req(j, "value", v.value);
  if (v.value.is_null()) throw ParseError("value", "null is not allowed");
}

void to_json(Json& j, const Action& v) {
  j = Json::object();
  j["actionType"] = v.actionType;
  j["actionId"] = v.actionId;
  put_opt(j, "actionDescriptor", v.actionDescriptor);
  j["blockingType"] = v.blockingType;
  put_opt(j, "actionParameters", v.actionParameters);
  put_opt(j, "retriable", v.retriable);
}
void from_json(const Json& j, Action& v) {
  require_object(j);
  req(j, "actionType", v.actionType);
  req(j, "actionId", v.actionId);
  opt(j, "actionDescriptor", v.actionDescriptor);
  req(j, "blockingType", v.blockingType);
  opt(j, "actionParameters", v.actionParameters);
  opt(j, "retriable", v.retriable);
}

void to_json(Json& j, const AllowedDeviationXY& v) {
  j = Json{{"a", v.a}, {"b", v.b}, {"theta", v.theta}};
}
void from_json(const Json& j, AllowedDeviationXY& v) {
  require_object(j);
  req(j, "a", v.a);
  req(j, "b", v.b);
  req(j, "theta", v.theta);
  check_min("a", v.a, 0.0);
  check_min("b", v.b, 0.0);
  check_range("theta", v.theta, -kPiBound, kPiBound);
}

void to_json(Json& j, const NodePosition& v) {
  j = Json::object();
  j["x"] = v.x;
  j["y"] = v.y;
  put_opt(j, "theta", v.theta);
  put_opt(j, "allowedDeviationXY", v.allowedDeviationXY);
  put_opt(j, "allowedDeviationTheta", v.allowedDeviationTheta);
  j["mapId"] = v.mapId;
}
void from_json(const Json& j, NodePosition& v) {
  require_object(j);
  req(j, "x", v.x);
  req(j, "y", v.y);
  opt(j, "theta", v.theta);
  opt(j, "allowedDeviationXY", v.allowedDeviationXY);
  opt(j, "allowedDeviationTheta", v.allowedDeviationTheta);
  req(j, "mapId", v.mapId);
  check_range("theta", v.theta, -kPiBound, kPiBound);
  check_range("allowedDeviationTheta", v.allowedDeviationTheta, 0.0, kPiBound);
}

void to_json(Json& j, const Node& v) {
  j = Json::object();
  j["nodeId"] = v.nodeId;
  j["sequenceId"] = v.sequenceId;
  put_opt(j, "nodeDescriptor", v.nodeDescriptor);
  j["released"] = v.released;
  put_opt(j, "nodePosition", v.nodePosition);
  j["actions"] = v.actions;
}
void from_json(const Json& j, Node& v) {
  require_object(j);
  req(j, "nodeId", v.nodeId);
  req(j, "sequenceId", v.sequenceId);
  opt(j, "nodeDescriptor", v.nodeDescriptor);
  req(j, "released", v.released);
  opt(j, "nodePosition", v.nodePosition);
  req(j, "actions", v.actions);
}

void to_json(Json& j, const ControlPoint& v) {
  j = Json::object();
  j["x"] = v.x;
  j["y"] = v.y;
  put_opt(j, "weight", v.weight);
}
void from_json(const Json& j, ControlPoint& v) {
  require_object(j);
  req(j, "x", v.x);
  req(j, "y", v.y);
  opt(j, "weight", v.weight);
  if (v.weight && *v.weight <= 0.0) throw ParseError("weight", "must be > 0");
}

void to_json(Json& j, const Trajectory& v) {
  j = Json::object();
  put_opt(j, "degree", v.degree);
  put_opt(j, "knotVector", v.knotVector);
  j["controlPoints"] = v.controlPoints;
}
void from_json(const Json& j, Trajectory& v) {
  require_object(j);
  opt(j, "degree", v.degree);
  opt(j, "knotVector", v.knotVector);
  req(j, "controlPoints", v.controlPoints);
  if (v.degree && *v.degree < 1) throw ParseError("degree", "must be >= 1");
  if (v.knotVector) {
    for (std::size_t i = 0; i < v.knotVector->size(); ++i) {
      const double k = (*v.knotVector)[i];
      if (k < 0.0 || k > 1.0) {
        throw ParseError("knotVector[" + std::to_string(i) + "]", "knot outside [0, 1]");
      }
    }
  }
}

void to_json(Json& j, const Corridor& v) {
  j = Json::object();
  j["leftWidth"] = v.leftWidth;
  j["rightWidth"] = v.rightWidth;
  put_opt(j, "corridorReferencePoint", v.corridorReferencePoint);
  put_opt(j, "releaseRequired", v.releaseRequired);
  put_opt(j, "releaseLossBehavior", v.releaseLossBehavior);
}
void from_json(const Json& j, Corridor& v) {
  require_object(j);
  req(j, "leftWidth", v.leftWidth);
  req(j, "rightWidth", v.rightWidth);
  opt(j, "corridorReferencePoint", v.corridorReferencePoint);
  opt(j, "releaseRequired", v.releaseRequired);
  opt(j, "releaseLossBehavior", v.releaseLossBehavior);
  check_min("leftWidth", v.leftWidth, 0.0);
  check_min("rightWidth", v.rightWidth, 0.0);
}

void to_json(Json& j, const Edge& v) {
  j = Json::object();
  j["edgeId"] = v.edgeId;
  j["sequenceId"] = v.sequenceId;
  put_opt(j, "edgeDescriptor", v.edgeDescriptor);
  j["released"] = v.released;
  put_opt(j, "maximumSpeed", v.maximumSpeed);
  put_opt(j, "maximumMobileRobotHeight", v.maximumMobileRobotHeight);
  put_opt(j, "minimumLoadHandlingDeviceHeight", v.minimumLoadHandlingDeviceHeight);
  put_opt(j, "orientation", v.orientation);
  put_opt(j, "orientationType", v.orientationType);
  put_opt(j, "direction", v.direction);
  put_opt(j, "reachOrientationBeforeEntering", v.reachOrientationBeforeEntering);
  put_opt(j, "maximumRotationSpeed", v.maximumRotationSpeed);
  put_opt(j, "trajectory", v.trajectory);
  put_opt(j, "length", v.length);
  put_opt(j, "corridor", v.corridor);
  j["actions"] = v.actions;
}
void from_json(const Json& j, Edge& v) {
  require_object(j);
  req(j, "edgeId", v.edgeId);
  req(j, "sequenceId", v.sequenceId);
  opt(j, "edgeDescriptor", v.edgeDescriptor);
  req(j, "released", v.released);
  opt(j, "maximumSpeed", v.maximumSpeed);
  opt(j, "maximumMobileRobotHeight", v.maximumMobileRobotHeight);
  opt(j, "minimumLoadHandlingDeviceHeight", v.minimumLoadHandlingDeviceHeight);
  opt(j, "orientation", v.orientation);
  opt(j, "orientationType", v.orientationType);
  opt(j, "direction", v.direction);
  opt(j, "reachOrientationBeforeEntering", v.reachOrientationBeforeEntering);
  opt(j, "maximumRotationSpeed", v.maximumRotationSpeed);
  opt(j, "trajectory", v.trajectory);
  opt(j, "length", v.length);
  opt(j, "corridor", v.corridor);
  req(j, "actions", v.actions);
  check_range("orientation", v.orientation, -kPiBound, kPiBound);
}

void to_json(Json& j, const Order& v) {
  j = Json::object();
  write_header(j, v.header);
  j["orderId"] = v.orderId;
  j["orderUpdateId"] = v.orderUpdateId;
  put_opt(j, "orderDescription", v.orderDescription);
  j["nodes"] = v.nodes;
  j["edges"] = v.edges;
}
void from_json(const Json& j, Order& v) {
  read_header(j, v.header);
  req(j, "orderId", v.orderId);
  req(j, "orderUpdateId", v.orderUpdateId);
  opt(j, "orderDescription", v.orderDescription);
  req(j, "nodes", v.nodes);
  req(j, "edges", v.edges);
}

void to_json(Json& j, const InstantActions& v) {
  j = Json::object();
  write_header(j, v.header);
  j["actions"] = v.actions;
}
void from_json(const Json& j, InstantActions& v) {
  read_header(j, v.header);
  req(j, "actions", v.actions);
  for (std::size_t i = 0; i < v.actions.size(); ++i) {
    if (v.actions[i].blockingType != BlockingType::None) {
      throw ParseError("actions[" + std::to_string(i) + "].blockingType",
                       "instant actions shall use blockingType NONE");
    }
  }
}

// ---- responses --------------------------------------------------------------

void to_json(Json& j, const Response& v) {
  j = Json::object();
  j["requestId"] = v.requestId;
  j["grantType"] = v.grantType;
  put_opt(j, "leaseExpiry", v.leaseExpiry);
}
void from_json(const Json& j, Response& v) {
  require_object(j);
  req(j, "requestId", v.requestId);
  req(j, "grantType", v.grantType);
  opt(j, "leaseExpiry", v.leaseExpiry);
}

void to_json(Json& j, const Responses& v) {
  j = Json::object();
  write_header(j, v.header);
  j["responses"] = v.responses;
}
void from_json(const Json& j, Responses& v) {
  read_header(j, v.header);
  req(j, "responses", v.responses);
}

// ---- zoneSet ----------------------------------------------------------------

void to_json(Json& j, const Vertex& v) { j = Json{{"x", v.x}, {"y", v.y}}; }
void from_json(const Json& j, Vertex& v) {
  require_object(j);
  req(j, "x", v.x);
  req(j, "y", v.y);
}

void to_json(Json& j, const ZoneAction& v) {
  j = Json::object();
  j["actionType"] = v.actionType;
  put_opt(j, "actionDescriptor", v.actionDescriptor);
  j["blockingType"] = v.blockingType;
  put_opt(j, "actionParameters", v.actionParameters);
  put_opt(j, "retriable", v.retriable);
}
void from_json(const Json& j, ZoneAction& v) {
  require_object(j);
  req(j, "actionType", v.actionType);
  opt(j, "actionDescriptor", v.actionDescriptor);
  req(j, "blockingType", v.blockingType);
  opt(j, "actionParameters", v.actionParameters);
  opt(j, "retriable", v.retriable);
}

void to_json(Json& j, const Zone& v) {
  j = Json::object();
  j["zoneId"] = v.zoneId;
  j["zoneType"] = v.zoneType;
  put_opt(j, "zoneDescriptor", v.zoneDescriptor);
  j["vertices"] = v.vertices;
  put_opt(j, "maximumSpeed", v.maximumSpeed);
  put_opt(j, "entryActions", v.entryActions);
  put_opt(j, "duringActions", v.duringActions);
  put_opt(j, "exitActions", v.exitActions);
  put_opt(j, "releaseLossBehavior", v.releaseLossBehavior);
  put_opt(j, "priorityFactor", v.priorityFactor);
  put_opt(j, "penaltyFactor", v.penaltyFactor);
  put_opt(j, "direction", v.direction);
  put_opt(j, "directedLimitation", v.directedLimitation);
  put_opt(j, "bidirectedLimitation", v.bidirectedLimitation);
}
void from_json(const Json& j, Zone& v) {
  require_object(j);
  req(j, "zoneId", v.zoneId);
  req(j, "zoneType", v.zoneType);
  opt(j, "zoneDescriptor", v.zoneDescriptor);
  req(j, "vertices", v.vertices);
  if (v.vertices.size() < 3) throw ParseError("vertices", "a zone needs at least 3 vertices");
  opt(j, "maximumSpeed", v.maximumSpeed);
  opt(j, "entryActions", v.entryActions);
  opt(j, "duringActions", v.duringActions);
  opt(j, "exitActions", v.exitActions);
  opt(j, "releaseLossBehavior", v.releaseLossBehavior);
  opt(j, "priorityFactor", v.priorityFactor);
  opt(j, "penaltyFactor", v.penaltyFactor);
  opt(j, "direction", v.direction);
  opt(j, "directedLimitation", v.directedLimitation);
  opt(j, "bidirectedLimitation", v.bidirectedLimitation);
  // Conditional requirements of zoneSet.schema (allOf/if/then).
  auto need = [](bool present, const char* key) {
    if (!present) throw ParseError(key, "required for this zoneType");
  };
  switch (v.zoneType) {
    case ZoneType::SpeedLimit:
      need(v.maximumSpeed.has_value(), "maximumSpeed");
      break;
    case ZoneType::Action:
      need(v.entryActions.has_value(), "entryActions");
      need(v.duringActions.has_value(), "duringActions");
      need(v.exitActions.has_value(), "exitActions");
      break;
    case ZoneType::Priority:
      need(v.priorityFactor.has_value(), "priorityFactor");
      check_range("priorityFactor", v.priorityFactor, 0.0, 1.0);
      break;
    case ZoneType::Penalty:
      need(v.penaltyFactor.has_value(), "penaltyFactor");
      check_range("penaltyFactor", v.penaltyFactor, 0.0, 1.0);
      break;
    case ZoneType::Directed:
      need(v.direction.has_value(), "direction");
      need(v.directedLimitation.has_value(), "directedLimitation");
      break;
    case ZoneType::Bidirected:
      need(v.direction.has_value(), "direction");
      need(v.bidirectedLimitation.has_value(), "bidirectedLimitation");
      break;
    default:
      break;
  }
}

void to_json(Json& j, const ZoneSet& v) {
  j = Json::object();
  j["mapId"] = v.mapId;
  j["zoneSetId"] = v.zoneSetId;
  put_opt(j, "zoneSetDescriptor", v.zoneSetDescriptor);
  j["zones"] = v.zones;
}
void from_json(const Json& j, ZoneSet& v) {
  require_object(j);
  req(j, "mapId", v.mapId);
  req(j, "zoneSetId", v.zoneSetId);
  opt(j, "zoneSetDescriptor", v.zoneSetDescriptor);
  req(j, "zones", v.zones);
}

void to_json(Json& j, const ZoneSetMessage& v) {
  j = Json::object();
  write_header(j, v.header);
  j["zoneSet"] = v.zoneSet;
}
void from_json(const Json& j, ZoneSetMessage& v) {
  read_header(j, v.header);
  req(j, "zoneSet", v.zoneSet);
}

// ---- connection -------------------------------------------------------------

void to_json(Json& j, const Connection& v) {
  j = Json::object();
  write_header(j, v.header);
  j["connectionState"] = v.connectionState;
}
void from_json(const Json& j, Connection& v) {
  read_header(j, v.header);
  req(j, "connectionState", v.connectionState);
}

// ---- state ------------------------------------------------------------------

void to_json(Json& j, const MapInfo& v) {
  j = Json::object();
  j["mapId"] = v.mapId;
  j["mapVersion"] = v.mapVersion;
  put_opt(j, "mapDescriptor", v.mapDescriptor);
  j["mapStatus"] = v.mapStatus;
}
void from_json(const Json& j, MapInfo& v) {
  require_object(j);
  req(j, "mapId", v.mapId);
  req(j, "mapVersion", v.mapVersion);
  opt(j, "mapDescriptor", v.mapDescriptor);
  req(j, "mapStatus", v.mapStatus);
}

void to_json(Json& j, const ZoneSetInfo& v) {
  j = Json{{"zoneSetId", v.zoneSetId}, {"mapId", v.mapId}, {"zoneSetStatus", v.zoneSetStatus}};
}
void from_json(const Json& j, ZoneSetInfo& v) {
  require_object(j);
  req(j, "zoneSetId", v.zoneSetId);
  req(j, "mapId", v.mapId);
  req(j, "zoneSetStatus", v.zoneSetStatus);
}

void to_json(Json& j, const NodeStatePosition& v) {
  j = Json::object();
  j["x"] = v.x;
  j["y"] = v.y;
  put_opt(j, "theta", v.theta);
  j["mapId"] = v.mapId;
}
void from_json(const Json& j, NodeStatePosition& v) {
  require_object(j);
  req(j, "x", v.x);
  req(j, "y", v.y);
  opt(j, "theta", v.theta);
  req(j, "mapId", v.mapId);
  check_range("theta", v.theta, -kPiBound, kPiBound);
}

void to_json(Json& j, const NodeState& v) {
  j = Json::object();
  j["nodeId"] = v.nodeId;
  j["sequenceId"] = v.sequenceId;
  put_opt(j, "nodeDescriptor", v.nodeDescriptor);
  j["released"] = v.released;
  put_opt(j, "nodePosition", v.nodePosition);
}
void from_json(const Json& j, NodeState& v) {
  require_object(j);
  req(j, "nodeId", v.nodeId);
  req(j, "sequenceId", v.sequenceId);
  opt(j, "nodeDescriptor", v.nodeDescriptor);
  req(j, "released", v.released);
  opt(j, "nodePosition", v.nodePosition);
}

void to_json(Json& j, const EdgeState& v) {
  j = Json::object();
  j["edgeId"] = v.edgeId;
  j["sequenceId"] = v.sequenceId;
  put_opt(j, "edgeDescriptor", v.edgeDescriptor);
  j["released"] = v.released;
  put_opt(j, "trajectory", v.trajectory);
}
void from_json(const Json& j, EdgeState& v) {
  require_object(j);
  req(j, "edgeId", v.edgeId);
  req(j, "sequenceId", v.sequenceId);
  opt(j, "edgeDescriptor", v.edgeDescriptor);
  req(j, "released", v.released);
  opt(j, "trajectory", v.trajectory);
}

void to_json(Json& j, const PlannedPath& v) {
  j = Json::object();
  j["trajectory"] = v.trajectory;
  put_opt(j, "traversedNodes", v.traversedNodes);
}
void from_json(const Json& j, PlannedPath& v) {
  require_object(j);
  req(j, "trajectory", v.trajectory);
  opt(j, "traversedNodes", v.traversedNodes);
}

void to_json(Json& j, const Waypoint& v) {
  j = Json::object();
  j["x"] = v.x;
  j["y"] = v.y;
  put_opt(j, "theta", v.theta);
  j["eta"] = v.eta;
}
void from_json(const Json& j, Waypoint& v) {
  require_object(j);
  req(j, "x", v.x);
  req(j, "y", v.y);
  opt(j, "theta", v.theta);
  req(j, "eta", v.eta);
  check_range("theta", v.theta, -kPiBound, kPiBound);
}

void to_json(Json& j, const IntermediatePath& v) { j = Json{{"polyline", v.polyline}}; }
void from_json(const Json& j, IntermediatePath& v) {
  require_object(j);
  req(j, "polyline", v.polyline);
}

void to_json(Json& j, const MobileRobotPosition& v) {
  j = Json::object();
  j["x"] = v.x;
  j["y"] = v.y;
  j["theta"] = v.theta;
  j["mapId"] = v.mapId;
  j["localized"] = v.localized;
  put_opt(j, "localizationScore", v.localizationScore);
  put_opt(j, "deviationRange", v.deviationRange);
}
void from_json(const Json& j, MobileRobotPosition& v) {
  require_object(j);
  req(j, "x", v.x);
  req(j, "y", v.y);
  req(j, "theta", v.theta);
  req(j, "mapId", v.mapId);
  req(j, "localized", v.localized);
  opt(j, "localizationScore", v.localizationScore);
  opt(j, "deviationRange", v.deviationRange);
  check_range("theta", v.theta, -kPiBound, kPiBound);
  check_range("localizationScore", v.localizationScore, 0.0, 1.0);
  check_min("deviationRange", v.deviationRange, 0.0);
}

void to_json(Json& j, const Velocity& v) {
  j = Json::object();
  put_opt(j, "vx", v.vx);
  put_opt(j, "vy", v.vy);
  put_opt(j, "omega", v.omega);
}
void from_json(const Json& j, Velocity& v) {
  require_object(j);
  opt(j, "vx", v.vx);
  opt(j, "vy", v.vy);
  opt(j, "omega", v.omega);
}

void to_json(Json& j, const BoundingBoxReference& v) {
  j = Json::object();
  j["x"] = v.x;
  j["y"] = v.y;
  j["z"] = v.z;
  put_opt(j, "theta", v.theta);
}
void from_json(const Json& j, BoundingBoxReference& v) {
  require_object(j);
  req(j, "x", v.x);
  req(j, "y", v.y);
  req(j, "z", v.z);
  opt(j, "theta", v.theta);
}

void to_json(Json& j, const LoadDimensions& v) {
  j = Json::object();
  j["length"] = v.length;
  j["width"] = v.width;
  put_opt(j, "height", v.height);
}
void from_json(const Json& j, LoadDimensions& v) {
  require_object(j);
  req(j, "length", v.length);
  req(j, "width", v.width);
  opt(j, "height", v.height);
}

void to_json(Json& j, const Load& v) {
  j = Json::object();
  put_opt(j, "loadId", v.loadId);
  put_opt(j, "loadType", v.loadType);
  put_opt(j, "loadPosition", v.loadPosition);
  put_opt(j, "boundingBoxReference", v.boundingBoxReference);
  put_opt(j, "loadDimensions", v.loadDimensions);
  put_opt(j, "weight", v.weight);
}
void from_json(const Json& j, Load& v) {
  require_object(j);
  opt(j, "loadId", v.loadId);
  opt(j, "loadType", v.loadType);
  opt(j, "loadPosition", v.loadPosition);
  opt(j, "boundingBoxReference", v.boundingBoxReference);
  opt(j, "loadDimensions", v.loadDimensions);
  opt(j, "weight", v.weight);
  check_min("weight", v.weight, 0.0);
}

void to_json(Json& j, const ZoneRequest& v) {
  j = Json::object();
  j["requestId"] = v.requestId;
  j["requestType"] = v.requestType;
  j["zoneId"] = v.zoneId;
  j["zoneSetId"] = v.zoneSetId;
  j["requestStatus"] = v.requestStatus;
  put_opt(j, "trajectory", v.trajectory);
}
void from_json(const Json& j, ZoneRequest& v) {
  require_object(j);
  req(j, "requestId", v.requestId);
  req(j, "requestType", v.requestType);
  req(j, "zoneId", v.zoneId);
  req(j, "zoneSetId", v.zoneSetId);
  req(j, "requestStatus", v.requestStatus);
  opt(j, "trajectory", v.trajectory);
  if (v.requestType == RequestType::Corridor) {
    throw ParseError("requestType", "zoneRequest allows ACCESS or REPLANNING");
  }
}

void to_json(Json& j, const EdgeRequest& v) {
  j = Json::object();
  j["requestId"] = v.requestId;
  j["requestType"] = v.requestType;
  j["edgeId"] = v.edgeId;
  j["sequenceId"] = v.sequenceId;
  j["requestStatus"] = v.requestStatus;
}
void from_json(const Json& j, EdgeRequest& v) {
  require_object(j);
  req(j, "requestId", v.requestId);
  req(j, "requestType", v.requestType);
  req(j, "edgeId", v.edgeId);
  req(j, "sequenceId", v.sequenceId);
  req(j, "requestStatus", v.requestStatus);
  if (v.requestType != RequestType::Corridor) {
    throw ParseError("requestType", "edgeRequest allows CORRIDOR only");
  }
}

void to_json(Json& j, const ActionState& v) {
  j = Json::object();
  j["actionId"] = v.actionId;
  put_opt(j, "actionType", v.actionType);
  put_opt(j, "actionDescriptor", v.actionDescriptor);
  j["actionStatus"] = v.actionStatus;
  put_opt(j, "actionResult", v.actionResult);
}
void from_json(const Json& j, ActionState& v) {
  require_object(j);
  req(j, "actionId", v.actionId);
  opt(j, "actionType", v.actionType);
  opt(j, "actionDescriptor", v.actionDescriptor);
  req(j, "actionStatus", v.actionStatus);
  opt(j, "actionResult", v.actionResult);
}

void to_json(Json& j, const PowerSupply& v) {
  j = Json::object();
  j["stateOfCharge"] = v.stateOfCharge;
  put_opt(j, "batteryVoltage", v.batteryVoltage);
  put_opt(j, "batteryCurrent", v.batteryCurrent);
  put_opt(j, "batteryHealth", v.batteryHealth);
  j["charging"] = v.charging;
  put_opt(j, "range", v.range);
}
void from_json(const Json& j, PowerSupply& v) {
  require_object(j);
  req(j, "stateOfCharge", v.stateOfCharge);
  opt(j, "batteryVoltage", v.batteryVoltage);
  opt(j, "batteryCurrent", v.batteryCurrent);
  opt(j, "batteryHealth", v.batteryHealth);
  req(j, "charging", v.charging);
  opt(j, "range", v.range);
  check_range("stateOfCharge", v.stateOfCharge, 0.0, 100.0);
  if (v.batteryHealth && (*v.batteryHealth < 0 || *v.batteryHealth > 100)) {
    throw ParseError("batteryHealth", "outside [0, 100]");
  }
}

void to_json(Json& j, const ErrorReference& v) {
  j = Json{{"referenceKey", v.referenceKey}, {"referenceValue", v.referenceValue}};
}
void from_json(const Json& j, ErrorReference& v) {
  require_object(j);
  req(j, "referenceKey", v.referenceKey);
  req(j, "referenceValue", v.referenceValue);
}

void to_json(Json& j, const Translation& v) {
  j = Json{{"translationKey", v.translationKey}, {"translationValue", v.translationValue}};
}
void from_json(const Json& j, Translation& v) {
  require_object(j);
  req(j, "translationKey", v.translationKey);
  req(j, "translationValue", v.translationValue);
}

void to_json(Json& j, const Error& v) {
  j = Json::object();
  j["errorType"] = v.errorType;
  put_opt(j, "errorReferences", v.errorReferences);
  put_opt(j, "errorDescription", v.errorDescription);
  put_opt(j, "errorDescriptionTranslations", v.errorDescriptionTranslations);
  put_opt(j, "errorHint", v.errorHint);
  put_opt(j, "errorHintTranslations", v.errorHintTranslations);
  j["errorLevel"] = v.errorLevel;
}
void from_json(const Json& j, Error& v) {
  require_object(j);
  req(j, "errorType", v.errorType);
  opt(j, "errorReferences", v.errorReferences);
  opt(j, "errorDescription", v.errorDescription);
  opt(j, "errorDescriptionTranslations", v.errorDescriptionTranslations);
  opt(j, "errorHint", v.errorHint);
  opt(j, "errorHintTranslations", v.errorHintTranslations);
  req(j, "errorLevel", v.errorLevel);
}

void to_json(Json& j, const InfoReference& v) {
  j = Json{{"referenceKey", v.referenceKey}, {"referenceValue", v.referenceValue}};
}
void from_json(const Json& j, InfoReference& v) {
  require_object(j);
  req(j, "referenceKey", v.referenceKey);
  req(j, "referenceValue", v.referenceValue);
}

void to_json(Json& j, const Info& v) {
  j = Json::object();
  j["infoType"] = v.infoType;
  put_opt(j, "infoReferences", v.infoReferences);
  put_opt(j, "infoDescriptor", v.infoDescriptor);
  j["infoLevel"] = v.infoLevel;
}
void from_json(const Json& j, Info& v) {
  require_object(j);
  req(j, "infoType", v.infoType);
  opt(j, "infoReferences", v.infoReferences);
  opt(j, "infoDescriptor", v.infoDescriptor);
  req(j, "infoLevel", v.infoLevel);
}

void to_json(Json& j, const SafetyState& v) {
  j = Json{{"activeEmergencyStop", v.activeEmergencyStop}, {"fieldViolation", v.fieldViolation}};
}
void from_json(const Json& j, SafetyState& v) {
  require_object(j);
  req(j, "activeEmergencyStop", v.activeEmergencyStop);
  req(j, "fieldViolation", v.fieldViolation);
}

void to_json(Json& j, const State& v) {
  j = Json::object();
  write_header(j, v.header);
  put_opt(j, "maps", v.maps);
  put_opt(j, "zoneSets", v.zoneSets);
  j["orderId"] = v.orderId;
  j["orderUpdateId"] = v.orderUpdateId;
  j["lastNodeId"] = v.lastNodeId;
  j["lastNodeSequenceId"] = v.lastNodeSequenceId;
  j["nodeStates"] = v.nodeStates;
  j["edgeStates"] = v.edgeStates;
  put_opt(j, "plannedPath", v.plannedPath);
  put_opt(j, "intermediatePath", v.intermediatePath);
  put_opt(j, "mobileRobotPosition", v.mobileRobotPosition);
  put_opt(j, "velocity", v.velocity);
  put_opt(j, "loads", v.loads);
  j["driving"] = v.driving;
  put_opt(j, "paused", v.paused);
  put_opt(j, "newBaseRequest", v.newBaseRequest);
  put_opt(j, "zoneRequests", v.zoneRequests);
  put_opt(j, "edgeRequests", v.edgeRequests);
  put_opt(j, "distanceSinceLastNode", v.distanceSinceLastNode);
  j["actionStates"] = v.actionStates;
  j["instantActionStates"] = v.instantActionStates;
  put_opt(j, "zoneActionStates", v.zoneActionStates);
  j["powerSupply"] = v.powerSupply;
  j["operatingMode"] = v.operatingMode;
  j["errors"] = v.errors;
  put_opt(j, "information", v.information);
  j["safetyState"] = v.safetyState;
}
void from_json(const Json& j, State& v) {
  read_header(j, v.header);
  opt(j, "maps", v.maps);
  opt(j, "zoneSets", v.zoneSets);
  req(j, "orderId", v.orderId);
  req(j, "orderUpdateId", v.orderUpdateId);
  req(j, "lastNodeId", v.lastNodeId);
  req(j, "lastNodeSequenceId", v.lastNodeSequenceId);
  req(j, "nodeStates", v.nodeStates);
  req(j, "edgeStates", v.edgeStates);
  opt(j, "plannedPath", v.plannedPath);
  opt(j, "intermediatePath", v.intermediatePath);
  opt(j, "mobileRobotPosition", v.mobileRobotPosition);
  opt(j, "velocity", v.velocity);
  opt(j, "loads", v.loads);
  req(j, "driving", v.driving);
  opt(j, "paused", v.paused);
  opt(j, "newBaseRequest", v.newBaseRequest);
  opt(j, "zoneRequests", v.zoneRequests);
  opt(j, "edgeRequests", v.edgeRequests);
  opt(j, "distanceSinceLastNode", v.distanceSinceLastNode);
  req(j, "actionStates", v.actionStates);
  req(j, "instantActionStates", v.instantActionStates);
  opt(j, "zoneActionStates", v.zoneActionStates);
  req(j, "powerSupply", v.powerSupply);
  req(j, "operatingMode", v.operatingMode);
  req(j, "errors", v.errors);
  opt(j, "information", v.information);
  req(j, "safetyState", v.safetyState);
}

// ---- visualization -----------------------------------------------------------

void to_json(Json& j, const Visualization& v) {
  j = Json::object();
  write_header(j, v.header);
  j["referenceStateHeaderId"] = v.referenceStateHeaderId;
  put_opt(j, "plannedPath", v.plannedPath);
  put_opt(j, "intermediatePath", v.intermediatePath);
  put_opt(j, "mobileRobotPosition", v.mobileRobotPosition);
  put_opt(j, "velocity", v.velocity);
}
void from_json(const Json& j, Visualization& v) {
  read_header(j, v.header);
  req(j, "referenceStateHeaderId", v.referenceStateHeaderId);
  opt(j, "plannedPath", v.plannedPath);
  opt(j, "intermediatePath", v.intermediatePath);
  opt(j, "mobileRobotPosition", v.mobileRobotPosition);
  opt(j, "velocity", v.velocity);
}

// ---- factsheet ----------------------------------------------------------------

void to_json(Json& j, const TypeSpecification& v) {
  j = Json::object();
  j["seriesName"] = v.seriesName;
  put_opt(j, "seriesDescription", v.seriesDescription);
  j["mobileRobotKinematics"] = v.mobileRobotKinematics;
  j["mobileRobotClass"] = v.mobileRobotClass;
  j["maximumLoadMass"] = v.maximumLoadMass;
  j["localizationTypes"] = v.localizationTypes;
  j["navigationTypes"] = v.navigationTypes;
  put_opt(j, "supportedZones", v.supportedZones);
}
void from_json(const Json& j, TypeSpecification& v) {
  require_object(j);
  req(j, "seriesName", v.seriesName);
  opt(j, "seriesDescription", v.seriesDescription);
  req(j, "mobileRobotKinematics", v.mobileRobotKinematics);
  req(j, "mobileRobotClass", v.mobileRobotClass);
  req(j, "maximumLoadMass", v.maximumLoadMass);
  req(j, "localizationTypes", v.localizationTypes);
  req(j, "navigationTypes", v.navigationTypes);
  opt(j, "supportedZones", v.supportedZones);
  check_min("maximumLoadMass", v.maximumLoadMass, 0.0);
}

void to_json(Json& j, const PhysicalParameters& v) {
  j = Json::object();
  j["minimumSpeed"] = v.minimumSpeed;
  j["maximumSpeed"] = v.maximumSpeed;
  put_opt(j, "minimumAngularSpeed", v.minimumAngularSpeed);
  put_opt(j, "maximumAngularSpeed", v.maximumAngularSpeed);
  j["maximumAcceleration"] = v.maximumAcceleration;
  j["maximumDeceleration"] = v.maximumDeceleration;
  j["minimumHeight"] = v.minimumHeight;
  j["maximumHeight"] = v.maximumHeight;
  j["width"] = v.width;
  j["length"] = v.length;
}
void from_json(const Json& j, PhysicalParameters& v) {
  require_object(j);
  req(j, "minimumSpeed", v.minimumSpeed);
  req(j, "maximumSpeed", v.maximumSpeed);
  opt(j, "minimumAngularSpeed", v.minimumAngularSpeed);
  opt(j, "maximumAngularSpeed", v.maximumAngularSpeed);
  req(j, "maximumAcceleration", v.maximumAcceleration);
  req(j, "maximumDeceleration", v.maximumDeceleration);
  req(j, "minimumHeight", v.minimumHeight);
  req(j, "maximumHeight", v.maximumHeight);
  req(j, "width", v.width);
  req(j, "length", v.length);
  check_min("minimumSpeed", v.minimumSpeed, 0.0);
  check_min("maximumSpeed", v.maximumSpeed, 0.0);
  check_min("minimumAngularSpeed", v.minimumAngularSpeed, 0.0);
  check_min("maximumAngularSpeed", v.maximumAngularSpeed, 0.0);
  check_min("maximumAcceleration", v.maximumAcceleration, 0.0);
}

void to_json(Json& j, const MaximumStringLengths& v) {
  j = Json::object();
  put_opt(j, "maximumMessageLength", v.maximumMessageLength);
  put_opt(j, "maximumTopicSerialLength", v.maximumTopicSerialLength);
  put_opt(j, "maximumTopicElementLength", v.maximumTopicElementLength);
  put_opt(j, "maximumIdLength", v.maximumIdLength);
  put_opt(j, "idNumericalOnly", v.idNumericalOnly);
  put_opt(j, "maximumLoadIdLength", v.maximumLoadIdLength);
}
void from_json(const Json& j, MaximumStringLengths& v) {
  require_object(j);
  opt(j, "maximumMessageLength", v.maximumMessageLength);
  opt(j, "maximumTopicSerialLength", v.maximumTopicSerialLength);
  opt(j, "maximumTopicElementLength", v.maximumTopicElementLength);
  opt(j, "maximumIdLength", v.maximumIdLength);
  opt(j, "idNumericalOnly", v.idNumericalOnly);
  opt(j, "maximumLoadIdLength", v.maximumLoadIdLength);
}

void to_json(Json& j, const MaximumArrayLengths& v) {
  j = Json::object();
  put_opt(j, "order.nodes", v.orderNodes);
  put_opt(j, "order.edges", v.orderEdges);
  put_opt(j, "node.actions", v.nodeActions);
  put_opt(j, "edge.actions", v.edgeActions);
  put_opt(j, "action.actionParameters", v.actionActionParameters);
  put_opt(j, "instantActions", v.instantActions);
  put_opt(j, "trajectory.knotVector", v.trajectoryKnotVector);
  put_opt(j, "trajectory.controlPoints", v.trajectoryControlPoints);
  put_opt(j, "zoneSet.zones", v.zoneSetZones);
  put_opt(j, "state.nodeStates", v.stateNodeStates);
  put_opt(j, "state.edgeStates", v.stateEdgeStates);
  put_opt(j, "state.loads", v.stateLoads);
  put_opt(j, "state.actionStates", v.stateActionStates);
  put_opt(j, "state.instantActionStates", v.stateInstantActionStates);
  put_opt(j, "state.zoneActionStates", v.stateZoneActionStates);
  put_opt(j, "state.errors", v.stateErrors);
  put_opt(j, "state.information", v.stateInformation);
  put_opt(j, "error.errorReferences", v.errorErrorReferences);
  put_opt(j, "information.infoReferences", v.informationInfoReferences);
}
void from_json(const Json& j, MaximumArrayLengths& v) {
  require_object(j);
  opt(j, "order.nodes", v.orderNodes);
  opt(j, "order.edges", v.orderEdges);
  opt(j, "node.actions", v.nodeActions);
  opt(j, "edge.actions", v.edgeActions);
  opt(j, "action.actionParameters", v.actionActionParameters);
  opt(j, "instantActions", v.instantActions);
  opt(j, "trajectory.knotVector", v.trajectoryKnotVector);
  opt(j, "trajectory.controlPoints", v.trajectoryControlPoints);
  opt(j, "zoneSet.zones", v.zoneSetZones);
  opt(j, "state.nodeStates", v.stateNodeStates);
  opt(j, "state.edgeStates", v.stateEdgeStates);
  opt(j, "state.loads", v.stateLoads);
  opt(j, "state.actionStates", v.stateActionStates);
  opt(j, "state.instantActionStates", v.stateInstantActionStates);
  opt(j, "state.zoneActionStates", v.stateZoneActionStates);
  opt(j, "state.errors", v.stateErrors);
  opt(j, "state.information", v.stateInformation);
  opt(j, "error.errorReferences", v.errorErrorReferences);
  opt(j, "information.infoReferences", v.informationInfoReferences);
}

void to_json(Json& j, const Timing& v) {
  j = Json::object();
  j["minimumOrderInterval"] = v.minimumOrderInterval;
  j["minimumStateInterval"] = v.minimumStateInterval;
  put_opt(j, "defaultStateInterval", v.defaultStateInterval);
  put_opt(j, "visualizationInterval", v.visualizationInterval);
}
void from_json(const Json& j, Timing& v) {
  require_object(j);
  req(j, "minimumOrderInterval", v.minimumOrderInterval);
  req(j, "minimumStateInterval", v.minimumStateInterval);
  opt(j, "defaultStateInterval", v.defaultStateInterval);
  opt(j, "visualizationInterval", v.visualizationInterval);
  check_min("minimumOrderInterval", v.minimumOrderInterval, 0.0);
  check_min("minimumStateInterval", v.minimumStateInterval, 0.0);
  check_min("defaultStateInterval", v.defaultStateInterval, 0.0);
  check_min("visualizationInterval", v.visualizationInterval, 0.0);
}

void to_json(Json& j, const ProtocolLimits& v) {
  j = Json{{"maximumStringLengths", v.maximumStringLengths},
           {"maximumArrayLengths", v.maximumArrayLengths},
           {"timing", v.timing}};
}
void from_json(const Json& j, ProtocolLimits& v) {
  require_object(j);
  req(j, "maximumStringLengths", v.maximumStringLengths);
  req(j, "maximumArrayLengths", v.maximumArrayLengths);
  req(j, "timing", v.timing);
}

void to_json(Json& j, const OptionalParameter& v) {
  j = Json::object();
  j["parameter"] = v.parameter;
  j["support"] = v.support;
  put_opt(j, "description", v.description);
}
void from_json(const Json& j, OptionalParameter& v) {
  require_object(j);
  req(j, "parameter", v.parameter);
  req(j, "support", v.support);
  opt(j, "description", v.description);
}

void to_json(Json& j, const ActionParameterDefinition& v) {
  j = Json::object();
  j["key"] = v.key;
  j["valueDataType"] = v.valueDataType;
  put_opt(j, "description", v.description);
  put_opt(j, "isOptional", v.isOptional);
}
void from_json(const Json& j, ActionParameterDefinition& v) {
  require_object(j);
  req(j, "key", v.key);
  req(j, "valueDataType", v.valueDataType);
  opt(j, "description", v.description);
  opt(j, "isOptional", v.isOptional);
}

void to_json(Json& j, const MobileRobotAction& v) {
  j = Json::object();
  j["actionType"] = v.actionType;
  put_opt(j, "actionDescription", v.actionDescription);
  j["actionScopes"] = v.actionScopes;
  put_opt(j, "actionParameters", v.actionParameters);
  put_opt(j, "actionResult", v.actionResult);
  put_opt(j, "blockingTypes", v.blockingTypes);
  j["pauseAllowed"] = v.pauseAllowed;
  j["cancelAllowed"] = v.cancelAllowed;
}
void from_json(const Json& j, MobileRobotAction& v) {
  require_object(j);
  req(j, "actionType", v.actionType);
  opt(j, "actionDescription", v.actionDescription);
  req(j, "actionScopes", v.actionScopes);
  opt(j, "actionParameters", v.actionParameters);
  opt(j, "actionResult", v.actionResult);
  opt(j, "blockingTypes", v.blockingTypes);
  req(j, "pauseAllowed", v.pauseAllowed);
  req(j, "cancelAllowed", v.cancelAllowed);
}

void to_json(Json& j, const ProtocolFeatures& v) {
  j = Json{{"optionalParameters", v.optionalParameters},
           {"mobileRobotActions", v.mobileRobotActions}};
}
void from_json(const Json& j, ProtocolFeatures& v) {
  require_object(j);
  req(j, "optionalParameters", v.optionalParameters);
  req(j, "mobileRobotActions", v.mobileRobotActions);
}

void to_json(Json& j, const WheelPosition& v) {
  j = Json::object();
  j["x"] = v.x;
  j["y"] = v.y;
  put_opt(j, "theta", v.theta);
}
void from_json(const Json& j, WheelPosition& v) {
  require_object(j);
  req(j, "x", v.x);
  req(j, "y", v.y);
  opt(j, "theta", v.theta);
}

void to_json(Json& j, const WheelDefinition& v) {
  j = Json::object();
  j["type"] = v.type;
  j["isActiveDriven"] = v.isActiveDriven;
  j["isActiveSteered"] = v.isActiveSteered;
  j["position"] = v.position;
  j["diameter"] = v.diameter;
  j["width"] = v.width;
  put_opt(j, "centerDisplacement", v.centerDisplacement);
  put_opt(j, "constraints", v.constraints);
}
void from_json(const Json& j, WheelDefinition& v) {
  require_object(j);
  req(j, "type", v.type);
  req(j, "isActiveDriven", v.isActiveDriven);
  req(j, "isActiveSteered", v.isActiveSteered);
  req(j, "position", v.position);
  req(j, "diameter", v.diameter);
  req(j, "width", v.width);
  opt(j, "centerDisplacement", v.centerDisplacement);
  opt(j, "constraints", v.constraints);
}

void to_json(Json& j, const Envelope2d& v) {
  j = Json::object();
  j["envelope2dId"] = v.envelope2dId;
  j["vertices"] = v.vertices;
  put_opt(j, "description", v.description);
}
void from_json(const Json& j, Envelope2d& v) {
  require_object(j);
  req(j, "envelope2dId", v.envelope2dId);
  req(j, "vertices", v.vertices);
  opt(j, "description", v.description);
}

void to_json(Json& j, const Envelope3d& v) {
  j = Json::object();
  j["envelope3dId"] = v.envelope3dId;
  j["format"] = v.format;
  put_opt(j, "data", v.data);
  put_opt(j, "url", v.url);
  put_opt(j, "description", v.description);
}
void from_json(const Json& j, Envelope3d& v) {
  require_object(j);
  req(j, "envelope3dId", v.envelope3dId);
  req(j, "format", v.format);
  opt(j, "data", v.data);
  if (v.data && !v.data->is_object()) throw ParseError("data", "expected object");
  opt(j, "url", v.url);
  opt(j, "description", v.description);
}

void to_json(Json& j, const MobileRobotGeometry& v) {
  j = Json::object();
  put_opt(j, "wheelDefinitions", v.wheelDefinitions);
  put_opt(j, "envelopes2d", v.envelopes2d);
  put_opt(j, "envelopes3d", v.envelopes3d);
}
void from_json(const Json& j, MobileRobotGeometry& v) {
  require_object(j);
  opt(j, "wheelDefinitions", v.wheelDefinitions);
  opt(j, "envelopes2d", v.envelopes2d);
  opt(j, "envelopes3d", v.envelopes3d);
}

void to_json(Json& j, const LoadSet& v) {
  j = Json::object();
  j["setName"] = v.setName;
  j["loadType"] = v.loadType;
  put_opt(j, "loadPositions", v.loadPositions);
  put_opt(j, "boundingBoxReference", v.boundingBoxReference);
  put_opt(j, "loadDimensions", v.loadDimensions);
  put_opt(j, "maximumWeight", v.maximumWeight);
  put_opt(j, "minimumLoadhandlingHeight", v.minimumLoadhandlingHeight);
  put_opt(j, "maximumLoadhandlingHeight", v.maximumLoadhandlingHeight);
  put_opt(j, "minimumLoadhandlingDepth", v.minimumLoadhandlingDepth);
  put_opt(j, "maximumLoadhandlingDepth", v.maximumLoadhandlingDepth);
  put_opt(j, "minimumLoadhandlingTilt", v.minimumLoadhandlingTilt);
  put_opt(j, "maximumLoadhandlingTilt", v.maximumLoadhandlingTilt);
  put_opt(j, "maximumSpeed", v.maximumSpeed);
  put_opt(j, "maximumAcceleration", v.maximumAcceleration);
  put_opt(j, "maximumDeceleration", v.maximumDeceleration);
  put_opt(j, "pickTime", v.pickTime);
  put_opt(j, "dropTime", v.dropTime);
  put_opt(j, "description", v.description);
}
void from_json(const Json& j, LoadSet& v) {
  require_object(j);
  req(j, "setName", v.setName);
  req(j, "loadType", v.loadType);
  opt(j, "loadPositions", v.loadPositions);
  opt(j, "boundingBoxReference", v.boundingBoxReference);
  opt(j, "loadDimensions", v.loadDimensions);
  opt(j, "maximumWeight", v.maximumWeight);
  opt(j, "minimumLoadhandlingHeight", v.minimumLoadhandlingHeight);
  opt(j, "maximumLoadhandlingHeight", v.maximumLoadhandlingHeight);
  opt(j, "minimumLoadhandlingDepth", v.minimumLoadhandlingDepth);
  opt(j, "maximumLoadhandlingDepth", v.maximumLoadhandlingDepth);
  opt(j, "minimumLoadhandlingTilt", v.minimumLoadhandlingTilt);
  opt(j, "maximumLoadhandlingTilt", v.maximumLoadhandlingTilt);
  opt(j, "maximumSpeed", v.maximumSpeed);
  opt(j, "maximumAcceleration", v.maximumAcceleration);
  opt(j, "maximumDeceleration", v.maximumDeceleration);
  opt(j, "pickTime", v.pickTime);
  opt(j, "dropTime", v.dropTime);
  opt(j, "description", v.description);
  check_min("maximumWeight", v.maximumWeight, 0.0);
  check_min("minimumLoadhandlingHeight", v.minimumLoadhandlingHeight, 0.0);
  check_min("maximumLoadhandlingHeight", v.maximumLoadhandlingHeight, 0.0);
  check_min("maximumSpeed", v.maximumSpeed, 0.0);
  check_min("maximumAcceleration", v.maximumAcceleration, 0.0);
  check_min("pickTime", v.pickTime, 0.0);
  check_min("dropTime", v.dropTime, 0.0);
}

void to_json(Json& j, const LoadSpecification& v) {
  j = Json::object();
  put_opt(j, "loadPositions", v.loadPositions);
  put_opt(j, "loadSets", v.loadSets);
}
void from_json(const Json& j, LoadSpecification& v) {
  require_object(j);
  opt(j, "loadPositions", v.loadPositions);
  opt(j, "loadSets", v.loadSets);
}

void to_json(Json& j, const VersionInfo& v) { j = Json{{"key", v.key}, {"value", v.value}}; }
void from_json(const Json& j, VersionInfo& v) {
  require_object(j);
  req(j, "key", v.key);
  req(j, "value", v.value);
}

void to_json(Json& j, const NetworkConfiguration& v) {
  j = Json::object();
  put_opt(j, "dnsServers", v.dnsServers);
  put_opt(j, "ntpServers", v.ntpServers);
  put_opt(j, "localIpAddress", v.localIpAddress);
  put_opt(j, "netmask", v.netmask);
  put_opt(j, "defaultGateway", v.defaultGateway);
}
void from_json(const Json& j, NetworkConfiguration& v) {
  require_object(j);
  opt(j, "dnsServers", v.dnsServers);
  opt(j, "ntpServers", v.ntpServers);
  opt(j, "localIpAddress", v.localIpAddress);
  opt(j, "netmask", v.netmask);
  opt(j, "defaultGateway", v.defaultGateway);
}

void to_json(Json& j, const BatteryCharging& v) {
  j = Json::object();
  put_opt(j, "criticalLowChargingLevel", v.criticalLowChargingLevel);
  put_opt(j, "minimumDesiredChargingLevel", v.minimumDesiredChargingLevel);
  put_opt(j, "maximumDesiredChargingLevel", v.maximumDesiredChargingLevel);
  put_opt(j, "minimumChargingTime", v.minimumChargingTime);
}
void from_json(const Json& j, BatteryCharging& v) {
  require_object(j);
  opt(j, "criticalLowChargingLevel", v.criticalLowChargingLevel);
  opt(j, "minimumDesiredChargingLevel", v.minimumDesiredChargingLevel);
  opt(j, "maximumDesiredChargingLevel", v.maximumDesiredChargingLevel);
  opt(j, "minimumChargingTime", v.minimumChargingTime);
  check_range("criticalLowChargingLevel", v.criticalLowChargingLevel, 0.0, 100.0);
  check_range("minimumDesiredChargingLevel", v.minimumDesiredChargingLevel, 0.0, 100.0);
  check_range("maximumDesiredChargingLevel", v.maximumDesiredChargingLevel, 0.0, 100.0);
}

void to_json(Json& j, const MobileRobotConfiguration& v) {
  j = Json::object();
  put_opt(j, "versions", v.versions);
  put_opt(j, "network", v.network);
  put_opt(j, "batteryCharging", v.batteryCharging);
}
void from_json(const Json& j, MobileRobotConfiguration& v) {
  require_object(j);
  opt(j, "versions", v.versions);
  opt(j, "network", v.network);
  opt(j, "batteryCharging", v.batteryCharging);
}

void to_json(Json& j, const Factsheet& v) {
  j = Json::object();
  write_header(j, v.header);
  j["typeSpecification"] = v.typeSpecification;
  j["physicalParameters"] = v.physicalParameters;
  j["protocolLimits"] = v.protocolLimits;
  j["protocolFeatures"] = v.protocolFeatures;
  j["mobileRobotGeometry"] = v.mobileRobotGeometry;
  j["loadSpecification"] = v.loadSpecification;
  put_opt(j, "mobileRobotConfiguration", v.mobileRobotConfiguration);
}
void from_json(const Json& j, Factsheet& v) {
  read_header(j, v.header);
  req(j, "typeSpecification", v.typeSpecification);
  req(j, "physicalParameters", v.physicalParameters);
  req(j, "protocolLimits", v.protocolLimits);
  req(j, "protocolFeatures", v.protocolFeatures);
  req(j, "mobileRobotGeometry", v.mobileRobotGeometry);
  req(j, "loadSpecification", v.loadSpecification);
  opt(j, "mobileRobotConfiguration", v.mobileRobotConfiguration);
}

}  // namespace vda5050
