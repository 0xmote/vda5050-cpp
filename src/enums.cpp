// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
#include "vda5050/enums.hpp"

#include <array>
#include <utility>

namespace vda5050 {
namespace {

template <class E, std::size_t N>
std::string_view lookup(const std::array<std::pair<E, std::string_view>, N>& table, E value) {
  for (const auto& [e, s] : table) {
    if (e == value) return s;
  }
  return "";
}

template <class E, std::size_t N>
std::optional<E> reverse(const std::array<std::pair<E, std::string_view>, N>& table,
                         std::string_view text) {
  for (const auto& [e, s] : table) {
    if (s == text) return e;
  }
  return std::nullopt;
}

}  // namespace

#define VDA5050_ENUM_TABLE(E, ...)                                                   \
  namespace {                                                                        \
  constexpr std::array<std::pair<E, std::string_view>,                               \
                       std::tuple_size_v<decltype(std::array{__VA_ARGS__})>>         \
      k##E##Table{{__VA_ARGS__}};                                                    \
  }                                                                                  \
  std::string_view to_string(E value) { return lookup(k##E##Table, value); }         \
  std::optional<E> from_string(std::string_view text, E*) { return reverse(k##E##Table, text); }

using P_BT = std::pair<BlockingType, std::string_view>;
VDA5050_ENUM_TABLE(BlockingType, P_BT{BlockingType::None, "NONE"}, P_BT{BlockingType::Soft, "SOFT"},
                   P_BT{BlockingType::Single, "SINGLE"}, P_BT{BlockingType::Hard, "HARD"})

using P_AS = std::pair<ActionStatus, std::string_view>;
VDA5050_ENUM_TABLE(ActionStatus, P_AS{ActionStatus::Waiting, "WAITING"},
                   P_AS{ActionStatus::Initializing, "INITIALIZING"},
                   P_AS{ActionStatus::Running, "RUNNING"}, P_AS{ActionStatus::Paused, "PAUSED"},
                   P_AS{ActionStatus::Retriable, "RETRIABLE"},
                   P_AS{ActionStatus::Finished, "FINISHED"}, P_AS{ActionStatus::Failed, "FAILED"})

using P_OT = std::pair<OrientationType, std::string_view>;
VDA5050_ENUM_TABLE(OrientationType, P_OT{OrientationType::Global, "GLOBAL"},
                   P_OT{OrientationType::Tangential, "TANGENTIAL"})

using P_CRP = std::pair<CorridorReferencePoint, std::string_view>;
VDA5050_ENUM_TABLE(CorridorReferencePoint,
                   P_CRP{CorridorReferencePoint::KinematicCenter, "KINEMATIC_CENTER"},
                   P_CRP{CorridorReferencePoint::Contour, "CONTOUR"})

using P_CRL = std::pair<CorridorReleaseLossBehavior, std::string_view>;
VDA5050_ENUM_TABLE(CorridorReleaseLossBehavior, P_CRL{CorridorReleaseLossBehavior::Stop, "STOP"},
                   P_CRL{CorridorReleaseLossBehavior::Return, "RETURN"})

using P_CS = std::pair<ConnectionState, std::string_view>;
VDA5050_ENUM_TABLE(ConnectionState, P_CS{ConnectionState::Online, "ONLINE"},
                   P_CS{ConnectionState::Offline, "OFFLINE"},
                   P_CS{ConnectionState::Hibernating, "HIBERNATING"},
                   P_CS{ConnectionState::ConnectionBroken, "CONNECTION_BROKEN"})

using P_GT = std::pair<GrantType, std::string_view>;
VDA5050_ENUM_TABLE(GrantType, P_GT{GrantType::Granted, "GRANTED"}, P_GT{GrantType::Queued, "QUEUED"},
                   P_GT{GrantType::Revoked, "REVOKED"}, P_GT{GrantType::Rejected, "REJECTED"})

using P_OM = std::pair<OperatingMode, std::string_view>;
VDA5050_ENUM_TABLE(OperatingMode, P_OM{OperatingMode::Startup, "STARTUP"},
                   P_OM{OperatingMode::Automatic, "AUTOMATIC"},
                   P_OM{OperatingMode::Semiautomatic, "SEMIAUTOMATIC"},
                   P_OM{OperatingMode::Intervened, "INTERVENED"},
                   P_OM{OperatingMode::Manual, "MANUAL"}, P_OM{OperatingMode::Service, "SERVICE"},
                   P_OM{OperatingMode::TeachIn, "TEACH_IN"})

using P_MS = std::pair<MapStatus, std::string_view>;
VDA5050_ENUM_TABLE(MapStatus, P_MS{MapStatus::Enabled, "ENABLED"},
                   P_MS{MapStatus::Disabled, "DISABLED"})

using P_ZSS = std::pair<ZoneSetStatus, std::string_view>;
VDA5050_ENUM_TABLE(ZoneSetStatus, P_ZSS{ZoneSetStatus::Enabled, "ENABLED"},
                   P_ZSS{ZoneSetStatus::Disabled, "DISABLED"})

using P_RT = std::pair<RequestType, std::string_view>;
VDA5050_ENUM_TABLE(RequestType, P_RT{RequestType::Access, "ACCESS"},
                   P_RT{RequestType::Replanning, "REPLANNING"},
                   P_RT{RequestType::Corridor, "CORRIDOR"})

using P_RS = std::pair<RequestStatus, std::string_view>;
VDA5050_ENUM_TABLE(RequestStatus, P_RS{RequestStatus::Requested, "REQUESTED"},
                   P_RS{RequestStatus::Queued, "QUEUED"}, P_RS{RequestStatus::Granted, "GRANTED"},
                   P_RS{RequestStatus::Revoked, "REVOKED"}, P_RS{RequestStatus::Expired, "EXPIRED"})

using P_EL = std::pair<ErrorLevel, std::string_view>;
VDA5050_ENUM_TABLE(ErrorLevel, P_EL{ErrorLevel::Warning, "WARNING"},
                   P_EL{ErrorLevel::Urgent, "URGENT"}, P_EL{ErrorLevel::Critical, "CRITICAL"},
                   P_EL{ErrorLevel::Fatal, "FATAL"})

using P_IL = std::pair<InfoLevel, std::string_view>;
VDA5050_ENUM_TABLE(InfoLevel, P_IL{InfoLevel::Info, "INFO"}, P_IL{InfoLevel::Debug, "DEBUG"})

using P_ES = std::pair<EStop, std::string_view>;
VDA5050_ENUM_TABLE(EStop, P_ES{EStop::Manual, "MANUAL"}, P_ES{EStop::Remote, "REMOTE"},
                   P_ES{EStop::None, "NONE"})

using P_ZT = std::pair<ZoneType, std::string_view>;
VDA5050_ENUM_TABLE(ZoneType, P_ZT{ZoneType::Blocked, "BLOCKED"},
                   P_ZT{ZoneType::LineGuided, "LINE_GUIDED"}, P_ZT{ZoneType::Release, "RELEASE"},
                   P_ZT{ZoneType::CoordinatedReplanning, "COORDINATED_REPLANNING"},
                   P_ZT{ZoneType::SpeedLimit, "SPEED_LIMIT"}, P_ZT{ZoneType::Action, "ACTION"},
                   P_ZT{ZoneType::Priority, "PRIORITY"}, P_ZT{ZoneType::Penalty, "PENALTY"},
                   P_ZT{ZoneType::Directed, "DIRECTED"}, P_ZT{ZoneType::Bidirected, "BIDIRECTED"})

using P_ZRL = std::pair<ZoneReleaseLossBehavior, std::string_view>;
VDA5050_ENUM_TABLE(ZoneReleaseLossBehavior, P_ZRL{ZoneReleaseLossBehavior::Stop, "STOP"},
                   P_ZRL{ZoneReleaseLossBehavior::Continue, "CONTINUE"},
                   P_ZRL{ZoneReleaseLossBehavior::Evacuate, "EVACUATE"})

using P_DL = std::pair<DirectedLimitation, std::string_view>;
VDA5050_ENUM_TABLE(DirectedLimitation, P_DL{DirectedLimitation::Soft, "SOFT"},
                   P_DL{DirectedLimitation::Restricted, "RESTRICTED"},
                   P_DL{DirectedLimitation::Strict, "STRICT"})

using P_BL = std::pair<BidirectedLimitation, std::string_view>;
VDA5050_ENUM_TABLE(BidirectedLimitation, P_BL{BidirectedLimitation::Soft, "SOFT"},
                   P_BL{BidirectedLimitation::Restricted, "RESTRICTED"})

using P_SC = std::pair<ActionScope, std::string_view>;
VDA5050_ENUM_TABLE(ActionScope, P_SC{ActionScope::Instant, "INSTANT"},
                   P_SC{ActionScope::Node, "NODE"}, P_SC{ActionScope::Edge, "EDGE"},
                   P_SC{ActionScope::Zone, "ZONE"})

using P_VDT = std::pair<ValueDataType, std::string_view>;
VDA5050_ENUM_TABLE(ValueDataType, P_VDT{ValueDataType::Bool, "BOOL"},
                   P_VDT{ValueDataType::Number, "NUMBER"},
                   P_VDT{ValueDataType::Integer, "INTEGER"},
                   P_VDT{ValueDataType::String, "STRING"},
                   P_VDT{ValueDataType::Object, "OBJECT"}, P_VDT{ValueDataType::Array, "ARRAY"})

using P_OPS = std::pair<OptionalParameterSupport, std::string_view>;
VDA5050_ENUM_TABLE(OptionalParameterSupport, P_OPS{OptionalParameterSupport::Supported, "SUPPORTED"},
                   P_OPS{OptionalParameterSupport::Required, "REQUIRED"})

#undef VDA5050_ENUM_TABLE

}  // namespace vda5050
