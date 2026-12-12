// Copyright 2026 vda5050-cpp contributors
// SPDX-License-Identifier: Apache-2.0
//
// Writes JSON produced by this library into <outdir>/<schema>/*.json so that
// validate_schemas.py can check it against the official VDA 5050 3.0.1 schemas:
//   - hand-built samples with every field populated and with only required fields
//   - messages actually published by vda5050::Vehicle during a short scenario
#include <filesystem>
#include <fstream>
#include <iostream>

#include "../unit/fakes.hpp"
#include "../unit/samples.hpp"

using namespace vda5050;
namespace fs = std::filesystem;

static void write(const fs::path& dir, const std::string& schema, const std::string& name,
                  const std::string& payload) {
  fs::create_directories(dir / schema);
  std::ofstream(dir / schema / (name + ".json")) << payload;
}

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: dump_samples <outdir>\n";
    return 2;
  }
  const fs::path out = argv[1];
  fs::remove_all(out);
  write(out, "order", "full", serialize(samples::full_order()));
  write(out, "order", "minimal", serialize(samples::minimal_order()));
  write(out, "instantActions", "full", serialize(samples::full_instant_actions()));
  write(out, "responses", "full", serialize(samples::full_responses()));
  write(out, "zoneSet", "full", serialize(samples::full_zone_set()));
  for (auto s : {ConnectionState::Online, ConnectionState::Offline, ConnectionState::Hibernating,
                 ConnectionState::ConnectionBroken}) {
    write(out, "connection", std::string(to_string(s)), serialize(samples::connection(s)));
  }
  write(out, "state", "full", serialize(samples::full_state()));
  write(out, "state", "minimal", serialize(samples::minimal_state()));
  write(out, "visualization", "full", serialize(samples::full_visualization()));
  write(out, "factsheet", "full", serialize(samples::full_factsheet()));
  write(out, "factsheet", "minimal", serialize(samples::minimal_factsheet()));

  // Messages published by a Vehicle (fake transport, external threading).
  auto transport = std::make_shared<test::FakeTransport>();
  auto driver = std::make_shared<test::FakeDriver>();
  auto status = std::make_shared<test::FakeStatus>();
  VehicleConfig cfg;
  cfg.manufacturer = "ExampleCo";
  cfg.serialNumber = "robot_01";
  cfg.threading = Threading::External;
  cfg.visualizationInterval = std::chrono::milliseconds(1);
  cfg.enableHibernation = true;
  cfg.optionalParameters = {
      {"order.nodes.nodePosition", OptionalParameterSupport::Supported, std::nullopt}};
  cfg.factsheet = samples::minimal_factsheet();
  cfg.factsheet.typeSpecification.supportedZones = std::vector<ZoneType>{ZoneType::Release};
  Vehicle v(cfg, transport, driver, status);
  ActionDefinition pick;
  pick.actionType = "pick";
  pick.scopes = {ActionScope::Node};
  pick.parameters = {{"height", ValueDataType::Number, "lift height", true}};
  pick.on_start = [](const ActionContext&, ActionReporter r) { r.finished("ok"); };
  v.register_action(pick);
  v.start();
  auto spin = [&v]() {
    for (int i = 0; i < 4; ++i) v.spin_some();
  };
  spin();
  Order o = samples::minimal_order();
  o.nodes[0].nodePosition = NodePosition{0, 0, std::nullopt, std::nullopt, std::nullopt, "map1"};
  o.nodes[0].actions = {samples::action("p1", BlockingType::Hard)};
  Node n1 = o.nodes[0];
  n1.nodeId = "n1";
  n1.sequenceId = 2;
  n1.actions = {};
  Edge e1;
  e1.edgeId = "e1";
  e1.sequenceId = 1;
  o.nodes.push_back(n1);
  o.edges.push_back(e1);
  transport->deliver(v.topics().topic(topic::kOrder), serialize(o));
  spin();
  transport->deliver(v.topics().topic(topic::kOrder), "{broken");  // VALIDATION_FAILURE
  InstantActions ia = samples::full_instant_actions();
  ia.actions = {Action{"unknownAction", "i9", std::nullopt, BlockingType::None, std::nullopt,
                       std::nullopt},
                Action{"startHibernation", "i10", std::nullopt, BlockingType::None, std::nullopt,
                       std::nullopt}};
  transport->deliver(v.topics().topic(topic::kInstantActions), serialize(ia));
  spin();
  v.stop();
  int n = 0;
  for (const auto& p : transport->published) {
    const std::string schema = p.topic.substr(p.topic.rfind('/') + 1);
    write(out, schema, "vehicle_" + std::to_string(n++), p.payload);
  }
  write(out, "connection", "vehicle_lastwill", transport->will_.payload);
  std::cout << "wrote samples to " << out << "\n";
  return 0;
}
