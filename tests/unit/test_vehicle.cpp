// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// Behaviour of vda5050::Vehicle against the rules of VDA 5050 3.0.1, driven
// without a broker (FakeTransport) and without threads (Threading::External).
#include <gtest/gtest.h>

#include <map>

#include "fakes.hpp"
#include "vda5050/vda5050.hpp"

using namespace vda5050;
using namespace vda5050::test;

namespace {

struct ActionLog {
  std::map<std::string, ActionReporter> running;
  std::vector<std::string> started, paused, resumed, canceled;
};

Node node(const std::string& id, std::uint32_t seq, bool released, double x) {
  Node n;
  n.nodeId = id;
  n.sequenceId = seq;
  n.released = released;
  n.nodePosition = NodePosition{x, 0.0, std::nullopt, std::nullopt, std::nullopt, "map1"};
  return n;
}

Edge edge(const std::string& id, std::uint32_t seq, bool released) {
  Edge e;
  e.edgeId = id;
  e.sequenceId = seq;
  e.released = released;
  return e;
}

/// Straight line order: nodes n<k> at x = k meters, k = first..first+count-1.
/// The first `released` nodes (and the edges between them) form the base.
/// sequenceIds start at seq0 (default 2 * first, i.e. a continuation of n0..).
Order line_order(const std::string& id, std::uint32_t update, std::uint32_t first, int count,
                 int released, std::optional<std::uint32_t> seq0 = std::nullopt) {
  Order o;
  o.header.headerId = update;
  o.header.timestamp = "2026-12-12T10:00:00.000Z";
  o.header.version = "3.0.1";
  o.header.manufacturer = "ExampleCo";
  o.header.serialNumber = "robot_01";
  o.orderId = id;
  o.orderUpdateId = update;
  for (int i = 0; i < count; ++i) {
    const std::uint32_t k = first + i;
    const std::uint32_t seq = seq0.value_or(2 * first) + 2 * i;
    o.nodes.push_back(node("n" + std::to_string(k), seq, i < released, k));
    if (i > 0) o.edges.push_back(edge("e" + std::to_string(k), seq - 1, i < released));
  }
  return o;
}

Action act(const std::string& type, const std::string& id, BlockingType bt) {
  Action a;
  a.actionType = type;
  a.actionId = id;
  a.blockingType = bt;
  return a;
}

class VehicleTest : public ::testing::Test {
 protected:
  void SetUp() override { make(); }

  void make(const std::function<void(VehicleConfig&)>& tweak = {}) {
    if (vehicle) vehicle->stop();
    vehicle.reset();
    transport = std::make_shared<FakeTransport>();
    driver = std::make_shared<FakeDriver>();
    status = std::make_shared<FakeStatus>();
    log = std::make_shared<ActionLog>();
    VehicleConfig cfg;
    cfg.manufacturer = "ExampleCo";
    cfg.serialNumber = "robot_01";
    cfg.threading = Threading::External;
    cfg.statusPollInterval = std::chrono::milliseconds(0);
    cfg.factsheet.typeSpecification.supportedZones =
        std::vector<ZoneType>{ZoneType::Release, ZoneType::CoordinatedReplanning,
                              ZoneType::Action, ZoneType::Blocked};
    cfg.optionalParameters = {
        {"order.nodes.nodePosition", OptionalParameterSupport::Supported, std::nullopt},
        {"order.nodes.nodePosition.allowedDeviationXY", OptionalParameterSupport::Supported,
         std::nullopt},
        {"order.edges.corridor", OptionalParameterSupport::Supported, std::nullopt}};
    if (tweak) tweak(cfg);
    vehicle = std::make_unique<Vehicle>(cfg, transport, driver, status);
    auto l = log;
    auto make_def = [l](const std::string& type, std::vector<ActionScope> scopes,
                        bool pause_allowed, bool cancel_allowed) {
      ActionDefinition d;
      d.actionType = type;
      d.scopes = std::move(scopes);
      d.pauseAllowed = pause_allowed;
      d.cancelAllowed = cancel_allowed;
      d.on_start = [l](const ActionContext& ctx, ActionReporter r) {
        l->started.push_back(ctx.action.actionId);
        l->running[ctx.action.actionId] = r;
      };
      d.on_pause = [l](const std::string& id) { l->paused.push_back(id); };
      d.on_resume = [l](const std::string& id) { l->resumed.push_back(id); };
      d.on_cancel = [l](const std::string& id) { l->canceled.push_back(id); };
      return d;
    };
    const std::vector<ActionScope> all{ActionScope::Instant, ActionScope::Node, ActionScope::Edge,
                                       ActionScope::Zone};
    vehicle->register_action(make_def("pick", {ActionScope::Node, ActionScope::Edge}, true, true));
    vehicle->register_action(make_def("lift", {ActionScope::Node}, false, false));
    vehicle->register_action(make_def("beep", all, false, true));
    ActionDefinition charge = make_def("startCharging", {ActionScope::Instant}, false, true);
    charge.parameters = {{"chargerId", ValueDataType::String, std::nullopt, false}};
    vehicle->register_action(charge);
    vehicle->start();
    spin();
  }

  void TearDown() override {
    if (vehicle) vehicle->stop();
  }

  void spin() {
    for (int i = 0; i < 4; ++i) vehicle->spin_some();
  }

  std::string topic(std::string_view name) const { return vehicle->topics().topic(name); }

  void send_order(const Order& o) {
    transport->deliver(topic(topic::kOrder), serialize(o));
    spin();
  }

  void send_instant(std::vector<Action> actions) {
    InstantActions m;
    m.header.timestamp = "2026-12-12T10:00:00.000Z";
    m.header.version = "3.0.1";
    m.header.manufacturer = "ExampleCo";
    m.header.serialNumber = "robot_01";
    m.actions = std::move(actions);
    transport->deliver(topic(topic::kInstantActions), serialize(m));
    spin();
  }

  void send_instant(const std::string& type, const std::string& id,
                    std::vector<ActionParameter> params = {}) {
    Action a = act(type, id, BlockingType::None);
    if (!params.empty()) a.actionParameters = params;
    send_instant(std::vector<Action>{a});
  }

  void reach(std::uint32_t seq) {
    vehicle->node_reached(seq);
    spin();
  }

  void report(const std::string& id, ActionStatus s) {
    log->running.at(id).report(s);
    spin();
  }

  State state() {
    auto states = transport->on_topic("/state");
    EXPECT_FALSE(states.empty());
    return parse<State>(states.back().payload);
  }

  std::optional<Error> error(const std::string& type) {
    for (const auto& e : state().errors) {
      if (e.errorType == type) return e;
    }
    return std::nullopt;
  }

  static std::optional<ActionStatus> status_in(const std::vector<ActionState>& list,
                                               const std::string& id) {
    for (const auto& a : list) {
      if (a.actionId == id) return a.actionStatus;
    }
    return std::nullopt;
  }
  std::optional<ActionStatus> order_action(const std::string& id) {
    return status_in(state().actionStates, id);
  }
  std::optional<ActionStatus> instant_action(const std::string& id) {
    return status_in(state().instantActionStates, id);
  }

  std::shared_ptr<FakeTransport> transport;
  std::shared_ptr<FakeDriver> driver;
  std::shared_ptr<FakeStatus> status;
  std::shared_ptr<ActionLog> log;
  std::unique_ptr<Vehicle> vehicle;
};

// ---------------------------------------------------------------------------
// connection, topics, factsheet
// ---------------------------------------------------------------------------

TEST_F(VehicleTest, LastWillIsConnectionBrokenRetainedQos1) {
  EXPECT_EQ(transport->will_.topic, "vda5050/v3/ExampleCo/robot_01/connection");
  EXPECT_EQ(transport->will_.qos, 1);
  EXPECT_TRUE(transport->will_.retained);
  EXPECT_EQ(parse<Connection>(transport->will_.payload).connectionState,
            ConnectionState::ConnectionBroken);
  auto conn = transport->on_topic("/connection");
  ASSERT_EQ(conn.size(), 1u);
  EXPECT_EQ(parse<Connection>(conn[0].payload).connectionState, ConnectionState::Online);
  EXPECT_TRUE(conn[0].retained);
  EXPECT_EQ(conn[0].qos, 1);
  vehicle->stop();
  conn = transport->on_topic("/connection");
  EXPECT_EQ(parse<Connection>(conn.back().payload).connectionState, ConnectionState::Offline);
  EXPECT_FALSE(transport->connected_);
}

TEST_F(VehicleTest, SubscribesWithQos0) {
  std::map<std::string, int> subs(transport->subscriptions.begin(), transport->subscriptions.end());
  EXPECT_EQ(subs.at("vda5050/v3/ExampleCo/robot_01/order"), 0);
  EXPECT_EQ(subs.at("vda5050/v3/ExampleCo/robot_01/instantActions"), 0);
  EXPECT_EQ(subs.at("vda5050/v3/ExampleCo/robot_01/zoneSet"), 0);
  EXPECT_EQ(subs.at("vda5050/v3/ExampleCo/robot_01/responses"), 0);
}

TEST_F(VehicleTest, StateHeaderAndInitialContent) {
  const auto states = transport->on_topic("/state");
  ASSERT_FALSE(states.empty());
  EXPECT_EQ(states[0].qos, 0);
  EXPECT_FALSE(states[0].retained);
  const State s = state();
  EXPECT_EQ(s.header.version, "3.0.1");
  EXPECT_EQ(s.header.manufacturer, "ExampleCo");
  EXPECT_EQ(s.orderId, "");
  EXPECT_EQ(s.lastNodeId, "");
  EXPECT_FALSE(s.driving);
  send_instant("stateRequest", "sr1");
  EXPECT_GT(state().header.headerId, s.header.headerId);
  EXPECT_EQ(instant_action("sr1"), ActionStatus::Finished);
}

TEST_F(VehicleTest, FactsheetListsBuiltinAndRegisteredActions) {
  const auto before = transport->on_topic("/factsheet").size();
  EXPECT_EQ(before, 1u);
  send_instant("factsheetRequest", "f1");
  auto fs = transport->on_topic("/factsheet");
  ASSERT_EQ(fs.size(), 2u);
  EXPECT_TRUE(fs.back().retained);
  const Factsheet f = parse<Factsheet>(fs.back().payload);
  std::map<std::string, MobileRobotAction> actions;
  for (const auto& a : f.protocolFeatures.mobileRobotActions) actions[a.actionType] = a;
  for (const char* t : {"cancelOrder", "startPause", "stopPause", "stateRequest",
                        "factsheetRequest", "pick", "lift", "beep", "enableZoneSet"}) {
    EXPECT_TRUE(actions.count(t)) << t;
  }
  EXPECT_TRUE(actions["pick"].pauseAllowed);
  EXPECT_FALSE(actions["lift"].cancelAllowed);
  EXPECT_EQ(f.protocolFeatures.optionalParameters.size(), 3u);
  EXPECT_EQ(instant_action("f1"), ActionStatus::Finished);
}

// ---------------------------------------------------------------------------
// order acceptance and traversal
// ---------------------------------------------------------------------------

TEST_F(VehicleTest, AcceptsOrderAndFollowsNodes) {
  send_order(line_order("o1", 0, 0, 3, 3));
  State s = state();
  EXPECT_EQ(s.orderId, "o1");
  EXPECT_EQ(s.lastNodeId, "n0");  // first node is trivially reached
  ASSERT_EQ(s.nodeStates.size(), 2u);
  EXPECT_EQ(s.nodeStates[0].nodeId, "n1");
  ASSERT_EQ(s.edgeStates.size(), 2u);
  ASSERT_EQ(driver->goals.size(), 1u);
  EXPECT_EQ(driver->goals[0].edge.edgeId, "e1");
  EXPECT_EQ(driver->goals[0].endNode.nodeId, "n1");
  EXPECT_EQ(driver->goals[0].lookahead.size(), 1u);
  EXPECT_TRUE(s.driving);

  reach(2);
  s = state();
  EXPECT_EQ(s.lastNodeId, "n1");
  EXPECT_EQ(s.lastNodeSequenceId, 2u);
  EXPECT_EQ(s.nodeStates.size(), 1u);
  EXPECT_EQ(s.edgeStates.size(), 1u);
  ASSERT_EQ(driver->goals.size(), 2u);
  EXPECT_EQ(driver->goals[1].endNode.nodeId, "n2");

  reach(4);
  s = state();
  EXPECT_EQ(s.lastNodeId, "n2");
  EXPECT_TRUE(s.nodeStates.empty());
  EXPECT_TRUE(s.edgeStates.empty());
  EXPECT_FALSE(s.driving);
}

TEST_F(VehicleTest, IgnoresNodeReachedOutOfSequence) {
  send_order(line_order("o1", 0, 0, 3, 3));
  reach(4);  // n2 is not next
  EXPECT_EQ(state().lastNodeId, "n0");
}

TEST_F(VehicleTest, RejectsMalformedOrder) {
  transport->deliver(topic(topic::kOrder), R"({"orderId":"x","orderUpdateId":0})");
  spin();
  auto e = error("VALIDATION_FAILURE");
  ASSERT_TRUE(e);
  EXPECT_EQ(e->errorLevel, ErrorLevel::Warning);
  ASSERT_TRUE(e->errorReferences);
  EXPECT_EQ((*e->errorReferences)[0].referenceValue, "x");
  EXPECT_EQ(state().orderId, "");
}

TEST_F(VehicleTest, RejectsInconsistentGraph) {
  Order o = line_order("o1", 0, 0, 3, 3);
  o.edges.pop_back();  // edges != nodes - 1
  send_order(o);
  EXPECT_TRUE(error("VALIDATION_FAILURE"));
  o = line_order("o1", 0, 0, 3, 3);
  o.nodes[1].released = false;  // released edge e1 ends in unreleased node
  send_order(o);
  EXPECT_TRUE(error("VALIDATION_FAILURE"));
  EXPECT_EQ(state().orderId, "");
}

TEST_F(VehicleTest, OtherOrderActive) {
  send_order(line_order("o1", 0, 0, 3, 3));
  send_order(line_order("o2", 0, 0, 2, 2));
  auto e = error("OTHER_ORDER_ACTIVE");
  ASSERT_TRUE(e);
  EXPECT_EQ(e->errorLevel, ErrorLevel::Warning);
  EXPECT_EQ(state().orderId, "o1");
  reach(2);
  reach(4);
  send_order(line_order("o2", 0, 2, 2, 2, 0));  // idle now; starts at n2
  EXPECT_EQ(state().orderId, "o2");
  EXPECT_FALSE(error("OTHER_ORDER_ACTIVE"));  // cleared on acceptance
}

TEST_F(VehicleTest, OrderUpdateIdRules) {
  send_order(line_order("o1", 0, 0, 3, 2));  // base n0-n1, horizon n2
  Order u = line_order("o1", 1, 1, 3, 3);    // stitching node n1
  send_order(u);
  EXPECT_EQ(state().orderUpdateId, 1u);
  send_order(line_order("o1", 0, 0, 3, 2));
  EXPECT_TRUE(error("OUTDATED_ORDER_UPDATE"));
  send_order(u);  // same id, same content -> ignored
  EXPECT_FALSE(error("SAME_ORDER_UPDATE_ID"));
  Order changed = u;
  changed.nodes.back().nodeId = "other";
  send_order(changed);
  EXPECT_TRUE(error("SAME_ORDER_UPDATE_ID"));
  EXPECT_EQ(state().orderUpdateId, 1u);
}

TEST_F(VehicleTest, StopsAtDecisionPointAndAcceptsStitchedUpdate) {
  Order o = line_order("o1", 0, 0, 4, 2);  // base n0,n1 ; horizon n2,n3
  o.nodes[2].actions = {act("pick", "h1", BlockingType::Hard)};
  send_order(o);
  State s = state();
  ASSERT_EQ(s.nodeStates.size(), 3u);  // n1 + horizon n2, n3
  EXPECT_FALSE(s.nodeStates[1].released);
  EXPECT_EQ(order_action("h1"), ActionStatus::Waiting);  // horizon actions are reported
  reach(2);
  EXPECT_EQ(driver->goals.size(), 1u);  // stops at the decision point n1
  // Not idle (horizon left): a new order is rejected.
  send_order(line_order("o9", 0, 1, 2, 2, 0));
  EXPECT_TRUE(error("OTHER_ORDER_ACTIVE"));
  // Update must start at the decision point n1/2.
  send_order(line_order("o1", 1, 2, 2, 2));  // starts at n2 -> not a continuation
  EXPECT_TRUE(error("VALIDATION_FAILURE"));
  Order u = line_order("o1", 1, 1, 3, 3);  // n1 (stitch), n2, n3 released, new action ids
  u.nodes[1].actions = {act("pick", "p2", BlockingType::Hard)};
  send_order(u);
  s = state();
  EXPECT_EQ(s.orderUpdateId, 1u);
  EXPECT_FALSE(order_action("h1").has_value());  // old horizon action removed
  EXPECT_EQ(order_action("p2"), ActionStatus::Waiting);
  ASSERT_EQ(s.nodeStates.size(), 2u);
  EXPECT_TRUE(s.nodeStates[0].released);
  ASSERT_EQ(driver->goals.size(), 2u);
  EXPECT_EQ(driver->goals[1].endNode.nodeId, "n2");
  EXPECT_FALSE(error("VALIDATION_FAILURE"));
}

TEST_F(VehicleTest, UpdateOfCompletedOrder) {
  send_order(line_order("o1", 0, 0, 2, 2));
  reach(2);
  send_order(line_order("o1", 1, 1, 2, 2));  // continues at n1 (step 10)
  EXPECT_EQ(state().orderUpdateId, 1u);
  EXPECT_EQ(driver->goals.back().endNode.nodeId, "n2");
}

TEST_F(VehicleTest, NewOrderMustStartWithUpdateIdZero) {
  send_order(line_order("o1", 3, 0, 2, 2));
  EXPECT_TRUE(error("VALIDATION_FAILURE"));
  EXPECT_EQ(state().orderId, "");
}

TEST_F(VehicleTest, StartNodeOutOfRange) {
  driver->start_reachable.reset();  // use built-in geometric check
  Order far = line_order("o1", 0, 5, 2, 2, 0);  // first node at x = 5 m, robot at 0
  send_order(far);
  auto e = error("START_NODE_OUT_OF_RANGE");
  ASSERT_TRUE(e);
  EXPECT_EQ((*e->errorReferences)[0].referenceValue, "o1");
  // An allowedDeviationXY ellipse that includes the robot makes it reachable.
  far.nodes[0].nodePosition->allowedDeviationXY = AllowedDeviationXY{6.0, 1.0, 0.0};
  send_order(far);
  EXPECT_EQ(state().orderId, "o1");
}

TEST_F(VehicleTest, UnsupportedOptionalParameter) {
  Order o = line_order("o1", 0, 0, 2, 2);
  o.edges[0].maximumSpeed = 1.0;  // not in optionalParameters
  send_order(o);
  auto e = error("UNSUPPORTED_PARAMETER");
  ASSERT_TRUE(e);
  EXPECT_EQ(e->errorLevel, ErrorLevel::Critical);
  EXPECT_EQ((*e->errorReferences)[0].referenceValue, "order.edges.maximumSpeed");
  // Descriptors are always accepted.
  o.edges[0].maximumSpeed.reset();
  o.edges[0].edgeDescriptor = "aisle 3";
  send_order(o);
  EXPECT_EQ(state().orderId, "o1");
  EXPECT_FALSE(error("UNSUPPORTED_PARAMETER"));
}

TEST_F(VehicleTest, InvalidOrderAction) {
  Order o = line_order("o1", 0, 0, 2, 2);
  o.nodes[1].actions = {act("teleport", "t1", BlockingType::Hard)};
  send_order(o);
  auto e = error("INVALID_ORDER_ACTION");
  ASSERT_TRUE(e);
  EXPECT_EQ((*e->errorReferences)[0].referenceKey, "actionId");
  EXPECT_EQ((*e->errorReferences)[0].referenceValue, "t1");
  o.nodes[1].actions = {act("startCharging", "c1", BlockingType::Hard)};  // instant-only
  send_order(o);
  EXPECT_EQ(state().orderId, "");
}

TEST_F(VehicleTest, OperatingModeNotAvailable) {
  status->set_mode(OperatingMode::Manual);
  spin();
  send_order(line_order("o1", 0, 0, 2, 2));
  EXPECT_TRUE(error("MOBILE_ROBOT_NOT_AVAILABLE"));
  status->set_mode(OperatingMode::Automatic);
  spin();
  EXPECT_FALSE(error("MOBILE_ROBOT_NOT_AVAILABLE"));
}

TEST_F(VehicleTest, NoRouteUnknownMapAndOrientation) {
  driver->route_ok = false;
  send_order(line_order("o1", 0, 0, 2, 2));
  EXPECT_TRUE(error("NO_ROUTE_TO_TARGET"));
  driver->route_ok = true;
  RobotStatus st = status->status();
  st.maps = std::vector<MapInfo>{{"otherMap", "1", std::nullopt, MapStatus::Enabled}};
  status->set(st);
  spin();
  send_order(line_order("o1", 0, 0, 2, 2));
  EXPECT_TRUE(error("UNKNOWN_MAP_ID"));
}

TEST_F(VehicleTest, ModeChangeToManualClearsOrder) {
  Order o = line_order("o1", 0, 0, 3, 3);
  o.nodes[2].actions = {act("pick", "p1", BlockingType::Hard)};
  send_order(o);
  status->set_mode(OperatingMode::Service);
  spin();
  const State s = state();
  EXPECT_TRUE(s.nodeStates.empty());
  EXPECT_EQ(order_action("p1"), ActionStatus::Failed);
  EXPECT_EQ(s.orderId, "o1");     // kept
  EXPECT_EQ(s.lastNodeId, "");    // SERVICE resets lastNodeId (table 11)
  EXPECT_EQ(driver->cancels, 1);
}

// ---------------------------------------------------------------------------
// actions and blocking types
// ---------------------------------------------------------------------------

TEST_F(VehicleTest, HardNodeActionBlocksDriving) {
  Order o = line_order("o1", 0, 0, 3, 3);
  o.nodes[1].actions = {act("pick", "p1", BlockingType::Hard)};
  send_order(o);
  EXPECT_EQ(order_action("p1"), ActionStatus::Waiting);
  reach(2);
  EXPECT_EQ(order_action("p1"), ActionStatus::Running);
  EXPECT_EQ(driver->goals.size(), 1u);  // HARD: no driving
  report("p1", ActionStatus::Finished);
  EXPECT_EQ(order_action("p1"), ActionStatus::Finished);
  EXPECT_EQ(driver->goals.size(), 2u);
}

TEST_F(VehicleTest, FirstNodeActionsRunImmediately) {
  Order o = line_order("o1", 0, 0, 2, 2);
  o.nodes[0].actions = {act("pick", "p0", BlockingType::Soft)};
  send_order(o);
  EXPECT_EQ(order_action("p0"), ActionStatus::Running);
  EXPECT_TRUE(driver->goals.empty());
  report("p0", ActionStatus::Finished);
  EXPECT_EQ(driver->goals.size(), 1u);
}

TEST_F(VehicleTest, ParallelThenSingle) {
  Order o = line_order("o1", 0, 0, 3, 3);
  o.nodes[1].actions = {act("beep", "b1", BlockingType::None), act("pick", "p1", BlockingType::Soft),
                        act("beep", "b2", BlockingType::Single)};
  send_order(o);
  reach(2);
  EXPECT_EQ(order_action("b1"), ActionStatus::Running);
  EXPECT_EQ(order_action("p1"), ActionStatus::Running);
  EXPECT_EQ(order_action("b2"), ActionStatus::Waiting);  // waits for the parallel set
  EXPECT_EQ(driver->goals.size(), 1u);                     // SOFT stops driving
  report("b1", ActionStatus::Finished);
  EXPECT_EQ(order_action("b2"), ActionStatus::Waiting);
  report("p1", ActionStatus::Finished);
  EXPECT_EQ(order_action("b2"), ActionStatus::Running);
  EXPECT_EQ(driver->goals.size(), 2u);  // SINGLE allows driving
}

TEST_F(VehicleTest, HardWaitsForPreviousParallelActions) {
  Order o = line_order("o1", 0, 0, 2, 2);
  o.nodes[1].actions = {act("beep", "b1", BlockingType::None),
                        act("pick", "p1", BlockingType::Hard),
                        act("beep", "b2", BlockingType::None)};
  send_order(o);
  reach(2);
  EXPECT_EQ(order_action("b1"), ActionStatus::Running);
  EXPECT_EQ(order_action("p1"), ActionStatus::Waiting);
  EXPECT_EQ(order_action("b2"), ActionStatus::Waiting);
  report("b1", ActionStatus::Finished);
  EXPECT_EQ(order_action("p1"), ActionStatus::Running);
  EXPECT_EQ(order_action("b2"), ActionStatus::Waiting);  // after HARD
  report("p1", ActionStatus::Finished);
  EXPECT_EQ(order_action("b2"), ActionStatus::Running);
}

TEST_F(VehicleTest, EdgeActionsRunWhileOnEdge) {
  Order o = line_order("o1", 0, 0, 3, 3);
  o.edges[0].actions = {act("beep", "eb", BlockingType::None)};
  send_order(o);
  EXPECT_EQ(order_action("eb"), ActionStatus::Running);  // entered e1
  EXPECT_EQ(driver->goals.size(), 1u);
  reach(2);  // edge left -> action finished
  EXPECT_EQ(order_action("eb"), ActionStatus::Finished);
  ASSERT_FALSE(log->canceled.empty());
  EXPECT_EQ(log->canceled.back(), "eb");
}

TEST_F(VehicleTest, ActionStatusTransitionsAndRetry) {
  Order o = line_order("o1", 0, 0, 2, 2);
  Action p = act("pick", "p1", BlockingType::Hard);
  p.retriable = true;
  o.nodes[1].actions = {p};
  send_order(o);
  reach(2);
  report("p1", ActionStatus::Initializing);
  EXPECT_EQ(order_action("p1"), ActionStatus::Initializing);
  report("p1", ActionStatus::Running);
  report("p1", ActionStatus::Failed);  // retriable -> RETRIABLE
  EXPECT_EQ(order_action("p1"), ActionStatus::Retriable);
  send_instant("retry", "r1", {{"actionId", "p1"}});
  EXPECT_EQ(instant_action("r1"), ActionStatus::Finished);
  EXPECT_EQ(order_action("p1"), ActionStatus::Running);
  report("p1", ActionStatus::Failed);
  send_instant("skipRetry", "s1", {{"actionId", "p1"}});
  EXPECT_EQ(order_action("p1"), ActionStatus::Failed);
  report("p1", ActionStatus::Finished);  // terminal: ignored
  EXPECT_EQ(order_action("p1"), ActionStatus::Failed);
  send_instant("retry", "r2", {{"actionId", "p1"}});
  EXPECT_EQ(instant_action("r2"), ActionStatus::Failed);
}

TEST_F(VehicleTest, WaitForTriggerAndTrigger) {
  Order o = line_order("o1", 0, 0, 2, 2);
  Action w = act("waitForTrigger", "w1", BlockingType::Hard);
  w.actionParameters = std::vector<ActionParameter>{{"triggerType", Json::array({"FLEET_CONTROL"})}};
  o.nodes[1].actions = {w};
  send_order(o);
  reach(2);
  EXPECT_EQ(order_action("w1"), ActionStatus::Running);
  vehicle->local_trigger("LOCAL");  // wrong type
  spin();
  EXPECT_EQ(order_action("w1"), ActionStatus::Running);
  send_instant("trigger", "t1");
  EXPECT_EQ(order_action("w1"), ActionStatus::Finished);
  EXPECT_EQ(instant_action("t1"), ActionStatus::Finished);
  send_instant("trigger", "t2");  // nothing waiting
  EXPECT_EQ(instant_action("t2"), ActionStatus::Failed);
}

TEST_F(VehicleTest, InvalidInstantActionAndClearing) {
  send_instant("teleport", "x1");
  EXPECT_EQ(instant_action("x1"), ActionStatus::Failed);
  auto e = error("INVALID_INSTANT_ACTION");
  ASSERT_TRUE(e);
  EXPECT_EQ((*e->errorReferences)[0].referenceValue, "x1");
  send_instant("startCharging", "c1");  // missing required parameter
  EXPECT_EQ(instant_action("c1"), ActionStatus::Failed);
  send_instant("startCharging", "c2", {{"chargerId", "CH1"}});
  EXPECT_EQ(instant_action("c2"), ActionStatus::Running);
  EXPECT_FALSE(error("INVALID_INSTANT_ACTION"));  // cleared by an accepted instant action
  send_instant("clearInstantActions", "clr");
  const State s = state();
  EXPECT_FALSE(status_in(s.instantActionStates, "x1").has_value());
  EXPECT_EQ(status_in(s.instantActionStates, "c2"), ActionStatus::Running);  // not terminal
  EXPECT_EQ(status_in(s.instantActionStates, "clr"), ActionStatus::Finished);
}

TEST_F(VehicleTest, PauseAndResume) {
  Order o = line_order("o1", 0, 0, 3, 3);
  o.edges[0].actions = {act("pick", "ep", BlockingType::None), act("beep", "eb", BlockingType::None)};
  send_order(o);
  send_instant("startPause", "sp");
  State s = state();
  EXPECT_TRUE(s.paused.value_or(false));
  EXPECT_FALSE(s.driving);
  EXPECT_EQ(instant_action("sp"), ActionStatus::Finished);
  EXPECT_EQ(driver->pauses, 1);
  EXPECT_EQ(order_action("ep"), ActionStatus::Paused);   // pauseAllowed
  EXPECT_EQ(order_action("eb"), ActionStatus::Running);  // not pauseAllowed
  reach(2);  // robot stopped right on n1
  EXPECT_EQ(driver->goals.size(), 1u);  // no new driving while paused
  send_instant("stopPause", "sq");
  s = state();
  EXPECT_FALSE(s.paused.value_or(true));
  EXPECT_EQ(driver->goals.size(), 2u);
  EXPECT_EQ(log->paused, std::vector<std::string>{"ep"});
}

TEST_F(VehicleTest, CancelOrder) {
  Order o = line_order("o1", 0, 0, 3, 3);
  o.nodes[1].actions = {act("pick", "p1", BlockingType::None)};
  o.nodes[2].actions = {act("pick", "p2", BlockingType::Hard)};
  send_order(o);
  reach(2);
  EXPECT_EQ(order_action("p1"), ActionStatus::Running);
  send_instant("cancelOrder", "c1");
  EXPECT_EQ(instant_action("c1"), ActionStatus::Running);  // until the robot stands still
  EXPECT_EQ(driver->cancels, 1);
  EXPECT_EQ(order_action("p1"), ActionStatus::Failed);  // running, cancelAllowed
  EXPECT_EQ(order_action("p2"), ActionStatus::Failed);  // scheduled
  vehicle->navigation_stopped();
  spin();
  State s = state();
  EXPECT_EQ(instant_action("c1"), ActionStatus::Finished);
  EXPECT_TRUE(s.nodeStates.empty());
  EXPECT_TRUE(s.edgeStates.empty());
  EXPECT_EQ(s.orderId, "o1");  // kept
  EXPECT_EQ(s.lastNodeId, "n1");
  // 6.1.3.1: update after cancel is rejected, a new order is accepted.
  send_order(line_order("o1", 1, 1, 2, 2));
  EXPECT_TRUE(error("ORDER_UPDATE_FOLLOWING_CANCEL"));
  send_order(line_order("o2", 0, 1, 2, 2, 0));
  EXPECT_EQ(state().orderId, "o2");
}

TEST_F(VehicleTest, CancelWaitsForNonCancelableAction) {
  Order o = line_order("o1", 0, 0, 2, 2);
  o.nodes[1].actions = {act("lift", "l1", BlockingType::Hard)};  // cancelAllowed = false
  send_order(o);
  reach(2);
  send_instant("cancelOrder", "c1");
  EXPECT_EQ(order_action("l1"), ActionStatus::Running);
  EXPECT_EQ(instant_action("c1"), ActionStatus::Running);
  EXPECT_EQ(driver->cancels, 0);  // not driving
  report("l1", ActionStatus::Finished);
  EXPECT_EQ(order_action("l1"), ActionStatus::Finished);
  EXPECT_EQ(instant_action("c1"), ActionStatus::Finished);
}

TEST_F(VehicleTest, CancelWithoutOrder) {
  send_instant("cancelOrder", "c1");
  EXPECT_EQ(instant_action("c1"), ActionStatus::Failed);
  auto e = error("NO_ORDER_TO_CANCEL");
  ASSERT_TRUE(e);
  EXPECT_EQ(e->errorLevel, ErrorLevel::Warning);
  EXPECT_EQ((*e->errorReferences)[0].referenceKey, "actionId");
  EXPECT_EQ((*e->errorReferences)[0].referenceValue, "c1");
  send_order(line_order("o1", 0, 0, 2, 2));
  send_instant("cancelOrder", "c2", {{"orderId", "other"}});  // orderId mismatch
  EXPECT_EQ(instant_action("c2"), ActionStatus::Failed);
  EXPECT_EQ(state().nodeStates.size(), 1u);
}

TEST_F(VehicleTest, NavigationFailedReportsNodeUnreachable) {
  send_order(line_order("o1", 0, 0, 3, 3));
  vehicle->navigation_failed(2, "blocked");
  spin();
  auto e = error("NODE_UNREACHABLE");
  ASSERT_TRUE(e);
  EXPECT_EQ(e->errorLevel, ErrorLevel::Critical);
  EXPECT_EQ((*e->errorReferences)[0].referenceValue, "n1");
  EXPECT_EQ(driver->goals.size(), 1u);  // no retry
}

TEST_F(VehicleTest, RobotErrorsAndFatalBlocksDriving) {
  Error fatal;
  fatal.errorType = "LOCALIZATION_ERROR";
  fatal.errorLevel = ErrorLevel::Fatal;
  vehicle->set_error(fatal);
  spin();
  send_order(line_order("o1", 0, 0, 2, 2));
  EXPECT_EQ(state().orderId, "o1");
  EXPECT_TRUE(driver->goals.empty());
  vehicle->clear_error("LOCALIZATION_ERROR");
  spin();
  EXPECT_FALSE(error("LOCALIZATION_ERROR"));
  EXPECT_EQ(driver->goals.size(), 1u);
}

TEST_F(VehicleTest, HardwarePause) {
  send_order(line_order("o1", 0, 0, 2, 2));
  vehicle->set_hardware_paused(true);
  spin();
  EXPECT_TRUE(state().paused.value_or(false));
  EXPECT_EQ(driver->pauses, 1);
  vehicle->set_hardware_paused(false);
  spin();
  EXPECT_FALSE(state().paused.value_or(true));
  EXPECT_EQ(driver->resumes, 1);
}

// ---------------------------------------------------------------------------
// zones, requests, responses
// ---------------------------------------------------------------------------

class ZoneTest : public VehicleTest {
 protected:
  void send_zone_set(const std::string& id, ZoneReleaseLossBehavior behavior) {
    ZoneSetMessage m;
    m.header.timestamp = "2026-12-12T10:00:00.000Z";
    m.header.version = "3.0.1";
    m.header.manufacturer = "ExampleCo";
    m.header.serialNumber = "robot_01";
    m.zoneSet.mapId = "map1";
    m.zoneSet.zoneSetId = id;
    Zone z;
    z.zoneId = "door";
    z.zoneType = ZoneType::Release;
    z.vertices = {{0, 0}, {1, 0}, {1, 1}};
    z.releaseLossBehavior = behavior;
    Zone a = z;
    a.zoneId = "beepzone";
    a.zoneType = ZoneType::Action;
    a.releaseLossBehavior.reset();
    a.entryActions = std::vector<ZoneAction>{ZoneAction{"beep", std::nullopt, BlockingType::None,
                                                        std::nullopt, std::nullopt}};
    a.duringActions = std::vector<ZoneAction>{};
    a.exitActions = std::vector<ZoneAction>{};
    m.zoneSet.zones = {z, a};
    transport->deliver(topic(topic::kZoneSet), serialize(m));
    spin();
  }
  void respond(const std::string& id, GrantType g, std::optional<std::string> lease = {}) {
    Responses r;
    r.header.timestamp = "2026-12-12T10:00:00.000Z";
    r.header.version = "3.0.1";
    r.header.manufacturer = "ExampleCo";
    r.header.serialNumber = "robot_01";
    r.responses = {Response{id, g, lease}};
    transport->deliver(topic(topic::kResponses), serialize(r));
    spin();
  }
  std::optional<ZoneRequest> zone_request(const std::string& id) {
    for (const auto& r : state().zoneRequests.value_or(std::vector<ZoneRequest>{})) {
      if (r.requestId == id) return r;
    }
    return std::nullopt;
  }
};

TEST_F(ZoneTest, ZoneSetStoredDisabledThenEnabled) {
  send_zone_set("zs1", ZoneReleaseLossBehavior::Stop);
  auto zs = state().zoneSets.value();
  ASSERT_EQ(zs.size(), 1u);
  EXPECT_EQ(zs[0].zoneSetStatus, ZoneSetStatus::Disabled);
  send_zone_set("zs1", ZoneReleaseLossBehavior::Stop);
  EXPECT_TRUE(error("DUPLICATE_ZONE_SET"));
  send_zone_set("zs2", ZoneReleaseLossBehavior::Stop);
  send_instant("enableZoneSet", "en1", {{"zoneSetId", "zs1"}});
  send_instant("enableZoneSet", "en2", {{"zoneSetId", "zs2"}});  // same map -> zs1 disabled
  zs = state().zoneSets.value();
  EXPECT_EQ(zs[0].zoneSetStatus, ZoneSetStatus::Disabled);
  EXPECT_EQ(zs[1].zoneSetStatus, ZoneSetStatus::Enabled);
  send_instant("deleteZoneSet", "del", {{"zoneSetId", "zs1"}});
  EXPECT_EQ(state().zoneSets->size(), 1u);
  send_instant("enableZoneSet", "en3", {{"zoneSetId", "nope"}});
  EXPECT_EQ(instant_action("en3"), ActionStatus::Failed);
}

TEST_F(ZoneTest, AccessRequestGrantRevokeAndExpire) {
  send_zone_set("zs1", ZoneReleaseLossBehavior::Stop);
  send_instant("enableZoneSet", "en1", {{"zoneSetId", "zs1"}});
  // Requests before enabling are refused locally; here the set is enabled.
  const std::string r1 = vehicle->request_zone_access("zs1", "door");
  spin();
  ASSERT_TRUE(zone_request(r1));
  EXPECT_EQ(zone_request(r1)->requestStatus, RequestStatus::Requested);
  EXPECT_EQ(zone_request(r1)->requestType, RequestType::Access);
  respond(r1, GrantType::Queued);
  EXPECT_EQ(zone_request(r1)->requestStatus, RequestStatus::Queued);
  respond(r1, GrantType::Granted);
  EXPECT_EQ(zone_request(r1)->requestStatus, RequestStatus::Granted);
  // Revoked before entering: removed from the state.
  respond(r1, GrantType::Revoked);
  EXPECT_FALSE(zone_request(r1));
  // Revoked inside the zone: kept as REVOKED + ZONE_RELEASE_LOST (STOP).
  const std::string r2 = vehicle->request_zone_access("zs1", "door");
  spin();
  respond(r2, GrantType::Granted);
  vehicle->request_in_use(r2);
  respond(r2, GrantType::Revoked);
  EXPECT_EQ(zone_request(r2)->requestStatus, RequestStatus::Revoked);
  auto e = error("ZONE_RELEASE_LOST");
  ASSERT_TRUE(e);
  EXPECT_EQ(e->errorLevel, ErrorLevel::Critical);
  vehicle->release_request(r2);  // left the zone
  spin();
  EXPECT_FALSE(zone_request(r2));
  EXPECT_FALSE(error("ZONE_RELEASE_LOST"));
  // Lease expiry while inside.
  const std::string r3 = vehicle->request_zone_access("zs1", "door");
  spin();
  vehicle->request_in_use(r3);
  respond(r3, GrantType::Granted, "2000-01-01T00:00:00.000Z");
  EXPECT_EQ(zone_request(r3)->requestStatus, RequestStatus::Expired);
  // Rejected: removed.
  const std::string r4 = vehicle->request_zone_access("zs1", "door");
  spin();
  respond(r4, GrantType::Rejected);
  EXPECT_FALSE(zone_request(r4));
}

TEST_F(ZoneTest, EvacuateBehaviorReportsWarning) {
  send_zone_set("zs1", ZoneReleaseLossBehavior::Evacuate);
  send_instant("enableZoneSet", "en1", {{"zoneSetId", "zs1"}});
  const std::string r = vehicle->request_zone_access("zs1", "door");
  spin();
  respond(r, GrantType::Granted);
  vehicle->request_in_use(r);
  respond(r, GrantType::Revoked);
  auto e = error("ZONE_RELEASE_LOSS_HANDLING");
  ASSERT_TRUE(e);
  EXPECT_EQ(e->errorLevel, ErrorLevel::Warning);
}

TEST_F(ZoneTest, CorridorRequest) {
  Order o = line_order("o1", 0, 0, 2, 2);
  o.edges[0].corridor = Corridor{0.5, 0.5, std::nullopt, true, CorridorReleaseLossBehavior::Return};
  send_order(o);
  const std::string r = vehicle->request_corridor("e1", 1);
  spin();
  auto er = state().edgeRequests.value();
  ASSERT_EQ(er.size(), 1u);
  EXPECT_EQ(er[0].requestType, RequestType::Corridor);
  respond(r, GrantType::Granted);
  vehicle->request_in_use(r);
  respond(r, GrantType::Revoked);
  EXPECT_TRUE(error("CORRIDOR_RELEASE_LOSS_HANDLING"));
  vehicle->request_corridor("e9", 99);  // not in the base
  spin();
  EXPECT_EQ(state().edgeRequests->size(), 1u);
}

TEST_F(ZoneTest, ZoneActionsReportedInZoneActionStates) {
  send_zone_set("zs1", ZoneReleaseLossBehavior::Stop);
  send_instant("enableZoneSet", "en1", {{"zoneSetId", "zs1"}});
  vehicle->execute_zone_actions("zs1", "beepzone", ZoneActionPhase::Entry);
  spin();
  auto za = state().zoneActionStates.value();
  ASSERT_EQ(za.size(), 1u);
  EXPECT_EQ(za[0].actionStatus, ActionStatus::Running);
  report(za[0].actionId, ActionStatus::Finished);
  send_instant("clearZoneActions", "cz");
  EXPECT_TRUE(state().zoneActionStates->empty());
}

// ---------------------------------------------------------------------------
// hibernation (3.0)
// ---------------------------------------------------------------------------

TEST_F(VehicleTest, Hibernation) {
  make([](VehicleConfig& c) { c.enableHibernation = true; });
  send_order(line_order("o1", 0, 0, 3, 3));
  send_instant("startHibernation", "h1");
  auto conn = transport->on_topic("/connection");
  EXPECT_EQ(parse<Connection>(conn.back().payload).connectionState, ConnectionState::Hibernating);
  EXPECT_EQ(instant_action("h1"), ActionStatus::Finished);
  EXPECT_TRUE(state().nodeStates.empty());  // order cleared
  const auto n_states = transport->on_topic("/state").size();
  send_order(line_order("o2", 0, 0, 2, 2));  // ignored
  send_instant("stateRequest", "sr");        // ignored
  EXPECT_EQ(transport->on_topic("/state").size(), n_states);
  send_instant("stopHibernation", "h2");
  conn = transport->on_topic("/connection");
  EXPECT_EQ(parse<Connection>(conn.back().payload).connectionState, ConnectionState::Online);
  EXPECT_EQ(instant_action("h2"), ActionStatus::Finished);
  EXPECT_EQ(state().orderId, "o1");
}

TEST_F(VehicleTest, HibernationDisabledByDefault) {
  send_instant("startHibernation", "h1");
  EXPECT_EQ(instant_action("h1"), ActionStatus::Failed);
  EXPECT_TRUE(error("INVALID_INSTANT_ACTION"));
}

}  // namespace
