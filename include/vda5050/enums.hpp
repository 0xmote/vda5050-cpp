// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// Enumerations of VDA 5050 3.0.1. Each value maps 1:1 to the string used on the
// wire (see the JSON schemas in schemas/vda5050-3.0.1). Extensible enums of the
// specification (errorType, actionType, mobileRobotKinematics, ...) are plain
// std::string in the message types instead.
#pragma once

#include <optional>
#include <string>
#include <string_view>

namespace vda5050 {

enum class BlockingType { None, Soft, Single, Hard };
enum class ActionStatus { Waiting, Initializing, Running, Paused, Retriable, Finished, Failed };
enum class OrientationType { Global, Tangential };
enum class CorridorReferencePoint { KinematicCenter, Contour };
enum class CorridorReleaseLossBehavior { Stop, Return };
enum class ConnectionState { Online, Offline, Hibernating, ConnectionBroken };
enum class GrantType { Granted, Queued, Revoked, Rejected };
enum class OperatingMode { Startup, Automatic, Semiautomatic, Intervened, Manual, Service, TeachIn };
enum class MapStatus { Enabled, Disabled };
enum class ZoneSetStatus { Enabled, Disabled };
enum class RequestType { Access, Replanning, Corridor };
enum class RequestStatus { Requested, Queued, Granted, Revoked, Expired };
enum class ErrorLevel { Warning, Urgent, Critical, Fatal };
enum class InfoLevel { Info, Debug };
enum class EStop { Manual, Remote, None };
enum class ZoneType {
  Blocked,
  LineGuided,
  Release,
  CoordinatedReplanning,
  SpeedLimit,
  Action,
  Priority,
  Penalty,
  Directed,
  Bidirected
};
enum class ZoneReleaseLossBehavior { Stop, Continue, Evacuate };
enum class DirectedLimitation { Soft, Restricted, Strict };
enum class BidirectedLimitation { Soft, Restricted };
enum class ActionScope { Instant, Node, Edge, Zone };
enum class ValueDataType { Bool, Number, Integer, String, Object, Array };
enum class OptionalParameterSupport { Supported, Required };

// to_string / from_string for every enum above.
#define VDA5050_DECLARE_ENUM_STRINGS(E)                            \
  std::string_view to_string(E value);                             \
  std::optional<E> from_string(std::string_view text, E* /*tag*/);

VDA5050_DECLARE_ENUM_STRINGS(BlockingType)
VDA5050_DECLARE_ENUM_STRINGS(ActionStatus)
VDA5050_DECLARE_ENUM_STRINGS(OrientationType)
VDA5050_DECLARE_ENUM_STRINGS(CorridorReferencePoint)
VDA5050_DECLARE_ENUM_STRINGS(CorridorReleaseLossBehavior)
VDA5050_DECLARE_ENUM_STRINGS(ConnectionState)
VDA5050_DECLARE_ENUM_STRINGS(GrantType)
VDA5050_DECLARE_ENUM_STRINGS(OperatingMode)
VDA5050_DECLARE_ENUM_STRINGS(MapStatus)
VDA5050_DECLARE_ENUM_STRINGS(ZoneSetStatus)
VDA5050_DECLARE_ENUM_STRINGS(RequestType)
VDA5050_DECLARE_ENUM_STRINGS(RequestStatus)
VDA5050_DECLARE_ENUM_STRINGS(ErrorLevel)
VDA5050_DECLARE_ENUM_STRINGS(InfoLevel)
VDA5050_DECLARE_ENUM_STRINGS(EStop)
VDA5050_DECLARE_ENUM_STRINGS(ZoneType)
VDA5050_DECLARE_ENUM_STRINGS(ZoneReleaseLossBehavior)
VDA5050_DECLARE_ENUM_STRINGS(DirectedLimitation)
VDA5050_DECLARE_ENUM_STRINGS(BidirectedLimitation)
VDA5050_DECLARE_ENUM_STRINGS(ActionScope)
VDA5050_DECLARE_ENUM_STRINGS(ValueDataType)
VDA5050_DECLARE_ENUM_STRINGS(OptionalParameterSupport)

#undef VDA5050_DECLARE_ENUM_STRINGS

/// Parse an enum from its wire string, e.g. `enum_from_string<BlockingType>("HARD")`.
template <class E>
std::optional<E> enum_from_string(std::string_view text) {
  return from_string(text, static_cast<E*>(nullptr));
}

/// True for 'FINISHED' and 'FAILED'.
inline bool is_terminal(ActionStatus s) {
  return s == ActionStatus::Finished || s == ActionStatus::Failed;
}

}  // namespace vda5050
