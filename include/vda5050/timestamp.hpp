// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <chrono>
#include <optional>
#include <string>
#include <string_view>

namespace vda5050 {

/// Format as ISO 8601 UTC with milliseconds: "2017-04-15T11:40:03.123Z" (section 7.2).
std::string format_timestamp(std::chrono::system_clock::time_point tp);

/// Current time formatted with format_timestamp().
std::string now_timestamp();

/// Parse an ISO 8601 date-time ("YYYY-MM-DDTHH:MM:SS[.fff...](Z|+hh:mm|-hh:mm)").
std::optional<std::chrono::system_clock::time_point> parse_timestamp(std::string_view text);

}  // namespace vda5050
