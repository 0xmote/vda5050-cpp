# All third-party dependencies are fetched as source and built with the project.
# Nothing is installed into the system.
include(FetchContent)
find_package(Threads REQUIRED)

set(FETCHCONTENT_QUIET ON)

# nlohmann/json 3.12.0 (MIT)
FetchContent_Declare(nlohmann_json
  URL https://github.com/nlohmann/json/releases/download/v3.12.0/json.tar.xz
  URL_HASH SHA256=42f6e95cad6ec532fd372391373363b62a14af6d771056dbfc86160e6dfff7aa
  DOWNLOAD_EXTRACT_TIMESTAMP TRUE
  EXCLUDE_FROM_ALL)
set(JSON_BuildTests OFF CACHE INTERNAL "")
set(JSON_Install OFF CACHE INTERNAL "")
FetchContent_MakeAvailable(nlohmann_json)

if(VDA5050_BUILD_MQTT)
  set(PAHO_BUILD_STATIC ON CACHE BOOL "" FORCE)
  set(PAHO_BUILD_SHARED OFF CACHE BOOL "" FORCE)
  set(PAHO_WITH_SSL ${VDA5050_MQTT_WITH_SSL} CACHE BOOL "" FORCE)
  set(PAHO_ENABLE_TESTING OFF CACHE BOOL "" FORCE)
  set(PAHO_BUILD_SAMPLES OFF CACHE BOOL "" FORCE)
  set(PAHO_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
  set(PAHO_BUILD_DOCUMENTATION OFF CACHE BOOL "" FORCE)
  set(PAHO_HIGH_PERFORMANCE ON CACHE BOOL "" FORCE)

  # Eclipse Paho MQTT C 1.3.16 (EPL-2.0 / EDL-1.0)
  FetchContent_Declare(paho_mqtt_c
    URL https://github.com/eclipse-paho/paho.mqtt.c/archive/refs/tags/v1.3.16.tar.gz
    URL_HASH SHA256=8b960f51edc7e03507637d987882bc486d8f4be6e79431bf99e2763344fd14c5
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    EXCLUDE_FROM_ALL)
  FetchContent_MakeAvailable(paho_mqtt_c)

  # Eclipse Paho MQTT C++ 1.6.0 (EPL-2.0 / EDL-1.0)
  # Its own CMake project expects an installed Paho C (find_package + install
  # export sets), so only the sources are fetched (SOURCE_SUBDIR points to a
  # folder without CMakeLists.txt) and compiled into a local static library.
  FetchContent_Declare(paho_mqtt_cpp
    URL https://github.com/eclipse-paho/paho.mqtt.cpp/archive/refs/tags/v1.6.0.tar.gz
    URL_HASH SHA256=73bdb408ae98812c5c2b7f00b2ae7c4fdb9798424abe5a7f7afb13c8fd462156
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    SOURCE_SUBDIR do-not-add-subdirectory)
  FetchContent_MakeAvailable(paho_mqtt_cpp)
  set(_pp ${paho_mqtt_cpp_SOURCE_DIR}/src)
  add_library(vda5050_paho_mqttpp STATIC
    ${_pp}/async_client.cpp ${_pp}/client.cpp ${_pp}/connect_options.cpp
    ${_pp}/create_options.cpp ${_pp}/disconnect_options.cpp ${_pp}/iclient_persistence.cpp
    ${_pp}/message.cpp ${_pp}/properties.cpp ${_pp}/reason_code.cpp
    ${_pp}/response_options.cpp ${_pp}/server_response.cpp ${_pp}/ssl_options.cpp
    ${_pp}/string_collection.cpp ${_pp}/token.cpp ${_pp}/topic.cpp ${_pp}/will_options.cpp)
  target_include_directories(vda5050_paho_mqttpp SYSTEM PUBLIC ${paho_mqtt_cpp_SOURCE_DIR}/include)
  set_target_properties(vda5050_paho_mqttpp PROPERTIES POSITION_INDEPENDENT_CODE ON)
  if(VDA5050_MQTT_WITH_SSL)
    target_link_libraries(vda5050_paho_mqttpp PUBLIC eclipse-paho-mqtt-c::paho-mqtt3as-static)
  else()
    target_link_libraries(vda5050_paho_mqttpp PUBLIC eclipse-paho-mqtt-c::paho-mqtt3a-static)
  endif()
  target_link_libraries(vda5050_paho_mqttpp PUBLIC Threads::Threads)
endif()

if(VDA5050_BUILD_TESTS)
  # GoogleTest 1.17.0 (BSD-3-Clause)
  FetchContent_Declare(googletest
    URL https://github.com/google/googletest/releases/download/v1.17.0/googletest-1.17.0.tar.gz
    URL_HASH SHA256=65fab701d9829d38cb77c14acdc431d2108bfdbf8979e40eb8ae567edf10b27c
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    EXCLUDE_FROM_ALL)
  set(INSTALL_GTEST OFF CACHE BOOL "" FORCE)
  set(BUILD_GMOCK OFF CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(googletest)
endif()
