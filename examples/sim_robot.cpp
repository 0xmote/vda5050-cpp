// Simulated mobile robot: drives straight lines between nodes at 1 m/s and
// executes pick/drop actions in 1 s. Usage: sim_robot [broker-uri] [serial]
#include <atomic>
#include <cmath>
#include <csignal>
#include <iostream>
#include <mutex>
#include <thread>

#include "vda5050/paho_transport.hpp"
#include "vda5050/vda5050.hpp"

using namespace vda5050;
std::atomic<bool> g_run{true};

class SimRobot : public NavigationDriver, public StatusProvider {
 public:
  Vehicle* vehicle = nullptr;
  void navigate(const NavigationGoal& g) override {
    std::lock_guard<std::mutex> l(m_);
    goal_ = g;
    active_ = true;
  }
  void pause() override { paused_ = true; }
  void resume() override { paused_ = false; }
  void cancel() override {  // stops immediately (freely navigating)
    std::lock_guard<std::mutex> l(m_);
    active_ = false;
    vehicle->navigation_stopped();
  }
  RobotStatus status() override {
    std::lock_guard<std::mutex> l(m_);
    RobotStatus s;
    s.position = MobileRobotPosition{x_, y_, 0.0, "map1", true, 1.0, 0.1};
    s.powerSupply.stateOfCharge = 80.0;
    s.driving = active_ && !paused_;
    return s;
  }
  void step(double dt) {  // called at 20 Hz by the simulation loop
    std::lock_guard<std::mutex> l(m_);
    if (!active_ || paused_ || !goal_.endNode.nodePosition) return;
    const double dx = goal_.endNode.nodePosition->x - x_, dy = goal_.endNode.nodePosition->y - y_;
    const double d = std::hypot(dx, dy), v = 1.0 * dt;
    if (d <= v) {
      x_ += dx, y_ += dy, active_ = false;
      vehicle->node_reached(goal_.endNode.sequenceId);
    } else {
      x_ += dx / d * v, y_ += dy / d * v;
    }
  }

 private:
  std::mutex m_;
  NavigationGoal goal_;
  bool active_ = false;
  std::atomic<bool> paused_{false};
  double x_ = 0.0, y_ = 0.0;
};

int main(int argc, char** argv) {
  const std::string uri = argc > 1 ? argv[1] : "tcp://localhost:1883";
  VehicleConfig cfg;
  cfg.manufacturer = "ExampleCo";
  cfg.serialNumber = argc > 2 ? argv[2] : "sim001";
  cfg.stateInterval = std::chrono::seconds(5);
  cfg.logger = [](const std::string& s) { std::cout << "[sim] " << s << std::endl; };
  for (const char* p : {"order.nodes.nodePosition", "order.nodes.nodePosition.theta",
                        "order.nodes.nodePosition.allowedDeviationXY", "order.edges.length"})
    cfg.optionalParameters.push_back({p, OptionalParameterSupport::Supported, std::nullopt});
  cfg.factsheet.typeSpecification = {"SimSeries", std::nullopt, "DIFFERENTIAL", "CARRIER", 100.0,
                                     {"NATURAL"}, {"AUTONOMOUS"}, std::nullopt};

  auto robot = std::make_shared<SimRobot>();
  auto transport =
      std::make_shared<PahoTransport>(PahoTransportOptions{uri, "sim_" + cfg.serialNumber});
  Vehicle vehicle(cfg, transport, robot, robot);
  robot->vehicle = &vehicle;
  for (const char* type : {"pick", "drop"}) {
    ActionDefinition def;
    def.actionType = type;
    def.scopes = {ActionScope::Node};
    def.on_start = [](const ActionContext&, ActionReporter r) {
      std::thread([r] {
        std::this_thread::sleep_for(std::chrono::seconds(1));
        r.finished("done");
      }).detach();
    };
    vehicle.register_action(def);
  }
  vehicle.start();
  std::signal(SIGINT, [](int) { g_run = false; });
  std::signal(SIGTERM, [](int) { g_run = false; });
  while (g_run) {
    robot->step(0.05);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  vehicle.stop();
}
