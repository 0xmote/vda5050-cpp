// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// MQTT topic layout of section 4.2:
//   interfaceName/majorVersion/manufacturer/serialNumber/topic
// e.g. "vda5050/v3/KIT/0001/order".
#pragma once

#include <string>
#include <string_view>

namespace vda5050 {

inline constexpr std::string_view kProtocolVersion = "3.0.1";  ///< header "version"
inline constexpr std::string_view kTopicMajorVersion = "v3";   ///< topic level

namespace topic {
inline constexpr std::string_view kOrder = "order";
inline constexpr std::string_view kInstantActions = "instantActions";
inline constexpr std::string_view kState = "state";
inline constexpr std::string_view kVisualization = "visualization";
inline constexpr std::string_view kConnection = "connection";
inline constexpr std::string_view kFactsheet = "factsheet";
inline constexpr std::string_view kZoneSet = "zoneSet";
inline constexpr std::string_view kResponses = "responses";
}  // namespace topic

struct TopicLayout {
  std::string interfaceName = "vda5050";
  std::string majorVersion = std::string(kTopicMajorVersion);
  std::string manufacturer;
  std::string serialNumber;

  /// Full topic name for e.g. topic::kState.
  std::string topic(std::string_view name) const;
  /// "interfaceName/majorVersion/manufacturer/serialNumber/"
  std::string prefix() const;
};

/// True if the string can be used as a topic level: no '/', '+', '#', '$' (section 4.2).
bool is_valid_topic_level(std::string_view level);

/// True if the serial number only uses A-Z a-z 0-9 _ . : - (section 4.2, table 1).
bool is_valid_serial_number(std::string_view serial);

}  // namespace vda5050
