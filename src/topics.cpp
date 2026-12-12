// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
#include "vda5050/topics.hpp"

#include <cctype>

namespace vda5050 {

std::string TopicLayout::prefix() const {
  return interfaceName + "/" + majorVersion + "/" + manufacturer + "/" + serialNumber + "/";
}

std::string TopicLayout::topic(std::string_view name) const {
  return prefix() + std::string(name);
}

bool is_valid_topic_level(std::string_view level) {
  if (level.empty()) return false;
  for (char c : level) {
    if (c == '/' || c == '+' || c == '#' || c == '$') return false;
  }
  return true;
}

bool is_valid_serial_number(std::string_view serial) {
  if (serial.empty()) return false;
  for (char c : serial) {
    const bool ok = std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '.' ||
                    c == ':' || c == '-';
    if (!ok) return false;
  }
  return true;
}

}  // namespace vda5050
