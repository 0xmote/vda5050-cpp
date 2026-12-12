// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>

#include "samples.hpp"
#include "vda5050/vda5050.hpp"

using namespace vda5050;

namespace {

template <class T>
void expect_round_trip(const T& original) {
  const std::string text = serialize(original);
  const T parsed = parse<T>(text);
  EXPECT_TRUE(json_equal(original, parsed)) << text;
  EXPECT_EQ(serialize(parsed), text);
}

Json order_json() { return to_json_value(samples::minimal_order()); }

}  // namespace

TEST(JsonRoundTrip, AllMessagesFull) {
  expect_round_trip(samples::full_order());
  expect_round_trip(samples::full_instant_actions());
  expect_round_trip(samples::full_responses());
  expect_round_trip(samples::full_zone_set());
  expect_round_trip(samples::connection());
  expect_round_trip(samples::full_state());
  expect_round_trip(samples::full_visualization());
  expect_round_trip(samples::full_factsheet());
}

TEST(JsonRoundTrip, AllMessagesMinimal) {
  expect_round_trip(samples::minimal_order());
  expect_round_trip(samples::minimal_state());
  expect_round_trip(samples::minimal_factsheet());
  expect_round_trip(samples::connection(ConnectionState::ConnectionBroken));
}

TEST(JsonRoundTrip, OptionalFieldsAreOmitted) {
  const Json j = to_json_value(samples::minimal_order());
  EXPECT_FALSE(j.contains("orderDescription"));
  EXPECT_FALSE(j["nodes"][0].contains("nodePosition"));
  EXPECT_TRUE(j["nodes"][0]["actions"].is_array());  // required, may be empty
  EXPECT_TRUE(j["edges"].is_array());
}

TEST(JsonRoundTrip, WireNamesOf30) {
  const Json s = to_json_value(samples::full_state());
  // 3.0 names (2.x: agvPosition, batteryState, safetyState.eStop)
  EXPECT_TRUE(s.contains("mobileRobotPosition"));
  EXPECT_TRUE(s.contains("powerSupply"));
  EXPECT_TRUE(s.contains("instantActionStates"));
  EXPECT_EQ(s["safetyState"]["activeEmergencyStop"], "NONE");
  EXPECT_EQ(s["zoneRequests"][0]["requestType"], "REPLANNING");
  const Json f = to_json_value(samples::full_factsheet());
  EXPECT_TRUE(f["protocolLimits"]["maximumArrayLengths"].contains("order.nodes"));
  EXPECT_TRUE(f.contains("mobileRobotGeometry"));
}

TEST(JsonParse, ActionParameterValueKeepsJsonType) {
  const Order o = parse<Order>(serialize(samples::full_order()));
  const Action& a = o.nodes[0].actions[0];
  ASSERT_NE(a.parameter("height"), nullptr);
  EXPECT_TRUE(a.parameter("height")->is_number_float());
  EXPECT_TRUE(a.parameter("count")->is_number_integer());
  EXPECT_TRUE(a.parameter("flag")->is_boolean());
  EXPECT_TRUE(a.parameter("list")->is_array());
  EXPECT_TRUE(a.parameter("obj")->is_object());
  EXPECT_EQ(a.parameter("missing"), nullptr);
}

TEST(JsonParse, MissingRequiredFieldReportsPath) {
  Json j = order_json();
  j["nodes"][0].erase("released");
  try {
    from_json_value<Order>(j);
    FAIL() << "expected ParseError";
  } catch (const ParseError& e) {
    EXPECT_EQ(e.path(), "nodes[0].released");
  }
}

TEST(JsonParse, RejectsWrongTypes) {
  Json j = order_json();
  j["orderUpdateId"] = -1;
  EXPECT_THROW(from_json_value<Order>(j), ParseError);
  j = order_json();
  j["orderUpdateId"] = 1.5;
  EXPECT_THROW(from_json_value<Order>(j), ParseError);
  j = order_json();
  j["orderUpdateId"] = 2.0;  // integral float is an integer for JSON Schema
  EXPECT_EQ(from_json_value<Order>(j).orderUpdateId, 2u);
  j = order_json();
  j["nodes"][0]["released"] = "true";
  EXPECT_THROW(from_json_value<Order>(j), ParseError);
  j = order_json();
  j["orderId"] = 5;
  EXPECT_THROW(from_json_value<Order>(j), ParseError);
}

TEST(JsonParse, RejectsUnknownEnumAndRanges) {
  Json j = order_json();
  j["nodes"][0]["actions"] = Json::array(
      {Json{{"actionType", "x"}, {"actionId", "1"}, {"blockingType", "BLOCKING"}}});
  EXPECT_THROW(from_json_value<Order>(j), ParseError);
  j = order_json();
  j["nodes"][0]["nodePosition"] = Json{{"x", 0}, {"y", 0}, {"theta", 4.0}, {"mapId", "m"}};
  EXPECT_THROW(from_json_value<Order>(j), ParseError);
  j = order_json();
  j["nodes"][0]["nodePosition"] =
      Json{{"x", 0}, {"y", 0}, {"allowedDeviationTheta", -0.1}, {"mapId", "m"}};
  EXPECT_THROW(from_json_value<Order>(j), ParseError);
}

TEST(JsonParse, InstantActionsRequireBlockingTypeNone) {
  Json j = to_json_value(samples::full_instant_actions());
  j["actions"][0]["blockingType"] = "HARD";
  EXPECT_THROW(from_json_value<InstantActions>(j), ParseError);
}

TEST(JsonParse, ZoneConditionalFields) {
  Json j = to_json_value(samples::full_zone_set());
  j["zoneSet"]["zones"][4].erase("maximumSpeed");  // SPEED_LIMIT
  EXPECT_THROW(from_json_value<ZoneSetMessage>(j), ParseError);
  j = to_json_value(samples::full_zone_set());
  j["zoneSet"]["zones"][0]["vertices"] = Json::array({Json{{"x", 0}, {"y", 0}}});
  EXPECT_THROW(from_json_value<ZoneSetMessage>(j), ParseError);
  j = to_json_value(samples::full_zone_set());
  j["zoneSet"]["zones"][6]["priorityFactor"] = 1.5;
  EXPECT_THROW(from_json_value<ZoneSetMessage>(j), ParseError);
}

TEST(JsonParse, IgnoresUnknownFields) {
  Json j = order_json();
  j["vendorExtension"] = {{"a", 1}};
  EXPECT_NO_THROW(from_json_value<Order>(j));
}

TEST(JsonParse, MalformedText) { EXPECT_THROW(parse<Order>("{not json"), ParseError); }

TEST(Enums, StringsRoundTrip) {
  EXPECT_EQ(to_string(OperatingMode::TeachIn), "TEACH_IN");
  EXPECT_EQ(to_string(ConnectionState::ConnectionBroken), "CONNECTION_BROKEN");
  EXPECT_EQ(to_string(ZoneType::CoordinatedReplanning), "COORDINATED_REPLANNING");
  EXPECT_EQ(enum_from_string<ActionStatus>("RETRIABLE"), ActionStatus::Retriable);
  EXPECT_FALSE(enum_from_string<ActionStatus>("retriable").has_value());
}

TEST(Timestamp, FormatAndParse) {
  const auto tp = parse_timestamp("2017-04-15T11:40:03.123Z");
  ASSERT_TRUE(tp.has_value());
  EXPECT_EQ(format_timestamp(*tp), "2017-04-15T11:40:03.123Z");
  const auto offset = parse_timestamp("2017-04-15T13:40:03.123+02:00");
  ASSERT_TRUE(offset.has_value());
  EXPECT_EQ(*offset, *tp);
  EXPECT_FALSE(parse_timestamp("2017-04-15 11:40:03").has_value());
  EXPECT_FALSE(parse_timestamp("2017-04-15T11:40:03").has_value());  // no zone
  const std::string now = now_timestamp();
  EXPECT_EQ(now.size(), 24u);
  EXPECT_EQ(now.back(), 'Z');
}

TEST(Topics, Layout) {
  TopicLayout t;
  t.manufacturer = "KIT";
  t.serialNumber = "0001";
  EXPECT_EQ(t.topic(topic::kOrder), "vda5050/v3/KIT/0001/order");
  EXPECT_TRUE(is_valid_serial_number("AB_12.3:x-y"));
  EXPECT_FALSE(is_valid_serial_number("a/b"));
  EXPECT_FALSE(is_valid_serial_number("a b"));
  EXPECT_FALSE(is_valid_topic_level("a+b"));
  EXPECT_FALSE(is_valid_topic_level("$SYS"));
}
