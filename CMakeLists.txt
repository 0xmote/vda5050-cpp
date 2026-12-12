cmake_minimum_required(VERSION 3.24)
project(vda5050_cpp VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(VDA5050_BUILD_MQTT "Build the Eclipse Paho MQTT transport" ON)
option(VDA5050_BUILD_EXAMPLES "Build examples" ON)
option(VDA5050_BUILD_TESTS "Build tests" ON)
option(VDA5050_MQTT_WITH_SSL "Build Paho with TLS (OpenSSL)" ON)

include(cmake/Dependencies.cmake)

# --- core library: message types, JSON, Vehicle logic (no MQTT dependency) ---
add_library(vda5050_core
  src/enums.cpp
  src/json.cpp
  src/timestamp.cpp
  src/topics.cpp
  src/vehicle.cpp
  src/vehicle_order.cpp
  src/vehicle_actions.cpp
  src/vehicle_zones.cpp
)
add_library(vda5050::core ALIAS vda5050_core)
target_include_directories(vda5050_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(vda5050_core PUBLIC nlohmann_json::nlohmann_json Threads::Threads)
target_compile_options(vda5050_core PRIVATE -Wall -Wextra -Wpedantic)

# --- MQTT transport (Eclipse Paho C++) ---
if(VDA5050_BUILD_MQTT)
  add_library(vda5050_mqtt src/paho_transport.cpp)
  add_library(vda5050::mqtt ALIAS vda5050_mqtt)
  target_link_libraries(vda5050_mqtt PUBLIC vda5050_core PRIVATE vda5050_paho_mqttpp)
  target_compile_options(vda5050_mqtt PRIVATE -Wall -Wextra)
endif()

if(VDA5050_BUILD_EXAMPLES AND VDA5050_BUILD_MQTT)
  add_executable(sim_robot examples/sim_robot.cpp)
  target_link_libraries(sim_robot PRIVATE vda5050::mqtt)
endif()

if(VDA5050_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
