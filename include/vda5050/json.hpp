// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// JSON (de)serialization of all VDA 5050 3.0.1 messages.
//
// Parsing is strict about what the schema requires: missing required fields,
// wrong JSON types, unknown enum values, negative or fractional integers and
// out-of-range bounded numbers raise vda5050::ParseError with the JSON path of
// the offending field. Unknown extra fields are ignored (JSON allows extensions).
#pragma once

#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

#include "vda5050/messages.hpp"

namespace vda5050 {

class ParseError : public std::runtime_error {
 public:
  ParseError(std::string path, std::string detail)
      : std::runtime_error(path.empty() ? detail : path + ": " + detail),
        path_(std::move(path)),
        detail_(std::move(detail)) {}
  /// JSON path of the offending field, e.g. "nodes[2].nodePosition.theta".
  const std::string& path() const { return path_; }
  /// Error text without the path.
  const std::string& detail() const { return detail_; }

 private:
  std::string path_;
  std::string detail_;
};

#define VDA5050_DECLARE_JSON(T)          \
  void to_json(Json& j, const T& value); \
  void from_json(const Json& j, T& value);

VDA5050_DECLARE_JSON(BlockingType)
VDA5050_DECLARE_JSON(ActionStatus)
VDA5050_DECLARE_JSON(OrientationType)
VDA5050_DECLARE_JSON(CorridorReferencePoint)
VDA5050_DECLARE_JSON(CorridorReleaseLossBehavior)
VDA5050_DECLARE_JSON(ConnectionState)
VDA5050_DECLARE_JSON(GrantType)
VDA5050_DECLARE_JSON(OperatingMode)
VDA5050_DECLARE_JSON(MapStatus)
VDA5050_DECLARE_JSON(ZoneSetStatus)
VDA5050_DECLARE_JSON(RequestType)
VDA5050_DECLARE_JSON(RequestStatus)
VDA5050_DECLARE_JSON(ErrorLevel)
VDA5050_DECLARE_JSON(InfoLevel)
VDA5050_DECLARE_JSON(EStop)
VDA5050_DECLARE_JSON(ZoneType)
VDA5050_DECLARE_JSON(ZoneReleaseLossBehavior)
VDA5050_DECLARE_JSON(DirectedLimitation)
VDA5050_DECLARE_JSON(BidirectedLimitation)
VDA5050_DECLARE_JSON(ActionScope)
VDA5050_DECLARE_JSON(ValueDataType)
VDA5050_DECLARE_JSON(OptionalParameterSupport)

VDA5050_DECLARE_JSON(ActionParameter)
VDA5050_DECLARE_JSON(Action)
VDA5050_DECLARE_JSON(AllowedDeviationXY)
VDA5050_DECLARE_JSON(NodePosition)
VDA5050_DECLARE_JSON(Node)
VDA5050_DECLARE_JSON(ControlPoint)
VDA5050_DECLARE_JSON(Trajectory)
VDA5050_DECLARE_JSON(Corridor)
VDA5050_DECLARE_JSON(Edge)
VDA5050_DECLARE_JSON(Order)
VDA5050_DECLARE_JSON(InstantActions)
VDA5050_DECLARE_JSON(Response)
VDA5050_DECLARE_JSON(Responses)
VDA5050_DECLARE_JSON(Vertex)
VDA5050_DECLARE_JSON(ZoneAction)
VDA5050_DECLARE_JSON(Zone)
VDA5050_DECLARE_JSON(ZoneSet)
VDA5050_DECLARE_JSON(ZoneSetMessage)
VDA5050_DECLARE_JSON(Connection)
VDA5050_DECLARE_JSON(MapInfo)
VDA5050_DECLARE_JSON(ZoneSetInfo)
VDA5050_DECLARE_JSON(NodeStatePosition)
VDA5050_DECLARE_JSON(NodeState)
VDA5050_DECLARE_JSON(EdgeState)
VDA5050_DECLARE_JSON(PlannedPath)
VDA5050_DECLARE_JSON(Waypoint)
VDA5050_DECLARE_JSON(IntermediatePath)
VDA5050_DECLARE_JSON(MobileRobotPosition)
VDA5050_DECLARE_JSON(Velocity)
VDA5050_DECLARE_JSON(BoundingBoxReference)
VDA5050_DECLARE_JSON(LoadDimensions)
VDA5050_DECLARE_JSON(Load)
VDA5050_DECLARE_JSON(ZoneRequest)
VDA5050_DECLARE_JSON(EdgeRequest)
VDA5050_DECLARE_JSON(ActionState)
VDA5050_DECLARE_JSON(PowerSupply)
VDA5050_DECLARE_JSON(ErrorReference)
VDA5050_DECLARE_JSON(Translation)
VDA5050_DECLARE_JSON(Error)
VDA5050_DECLARE_JSON(InfoReference)
VDA5050_DECLARE_JSON(Info)
VDA5050_DECLARE_JSON(SafetyState)
VDA5050_DECLARE_JSON(State)
VDA5050_DECLARE_JSON(Visualization)
VDA5050_DECLARE_JSON(TypeSpecification)
VDA5050_DECLARE_JSON(PhysicalParameters)
VDA5050_DECLARE_JSON(MaximumStringLengths)
VDA5050_DECLARE_JSON(MaximumArrayLengths)
VDA5050_DECLARE_JSON(Timing)
VDA5050_DECLARE_JSON(ProtocolLimits)
VDA5050_DECLARE_JSON(OptionalParameter)
VDA5050_DECLARE_JSON(ActionParameterDefinition)
VDA5050_DECLARE_JSON(MobileRobotAction)
VDA5050_DECLARE_JSON(ProtocolFeatures)
VDA5050_DECLARE_JSON(WheelPosition)
VDA5050_DECLARE_JSON(WheelDefinition)
VDA5050_DECLARE_JSON(Envelope2d)
VDA5050_DECLARE_JSON(Envelope3d)
VDA5050_DECLARE_JSON(MobileRobotGeometry)
VDA5050_DECLARE_JSON(LoadSet)
VDA5050_DECLARE_JSON(LoadSpecification)
VDA5050_DECLARE_JSON(VersionInfo)
VDA5050_DECLARE_JSON(NetworkConfiguration)
VDA5050_DECLARE_JSON(BatteryCharging)
VDA5050_DECLARE_JSON(MobileRobotConfiguration)
VDA5050_DECLARE_JSON(Factsheet)

#undef VDA5050_DECLARE_JSON

/// Serialize a message (or any sub-object) to a JSON value.
template <class T>
Json to_json_value(const T& value) {
  Json j;
  to_json(j, value);
  return j;
}

/// Serialize a message to compact JSON text.
template <class T>
std::string serialize(const T& value) {
  return to_json_value(value).dump();
}

/// Parse a JSON value into T. Throws ParseError.
template <class T>
T from_json_value(const Json& j) {
  T value{};
  from_json(j, value);
  return value;
}

/// Parse JSON text into T. Throws ParseError (also for malformed JSON).
template <class T>
T parse(std::string_view text) {
  Json j;
  try {
    j = Json::parse(text.begin(), text.end());
  } catch (const nlohmann::json::exception& e) {
    throw ParseError("", std::string("malformed JSON: ") + e.what());
  }
  return from_json_value<T>(j);
}

/// Structural equality through the JSON representation.
template <class T>
bool json_equal(const T& a, const T& b) {
  return to_json_value(a) == to_json_value(b);
}

}  // namespace vda5050
