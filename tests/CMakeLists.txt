include(GoogleTest)

add_executable(vda5050_unit_tests unit/test_json.cpp unit/test_vehicle.cpp)
target_link_libraries(vda5050_unit_tests PRIVATE vda5050::core GTest::gtest_main)
gtest_discover_tests(vda5050_unit_tests)

# Schema validation: C++ writes samples, Python (jsonschema, draft 2020-12) validates.
add_executable(vda5050_dump_samples schema/dump_samples.cpp)
target_link_libraries(vda5050_dump_samples PRIVATE vda5050::core)
find_package(Python3 COMPONENTS Interpreter)
if(Python3_FOUND)
  set(_samples ${CMAKE_CURRENT_BINARY_DIR}/schema_samples)
  add_test(NAME schema_dump_samples COMMAND vda5050_dump_samples ${_samples})
  add_test(NAME schema_validate_official_3_0_1
           COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/schema/validate_schemas.py
                   ${PROJECT_SOURCE_DIR}/schemas/vda5050-3.0.1 ${_samples})
  set_tests_properties(schema_validate_official_3_0_1 PROPERTIES DEPENDS schema_dump_samples)
endif()

# Integration: temporary mosquitto + sim_robot + mosquitto_pub/sub.
find_program(MOSQUITTO_EXECUTABLE mosquitto PATHS /usr/sbin /usr/local/sbin)
find_program(MOSQUITTO_PUB mosquitto_pub)
if(MOSQUITTO_EXECUTABLE AND MOSQUITTO_PUB AND TARGET sim_robot AND Python3_FOUND)
  add_test(NAME integration_mosquitto_sim_robot
           COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/integration/run_integration.py
                   $<TARGET_FILE:sim_robot> ${MOSQUITTO_EXECUTABLE}
                   ${PROJECT_SOURCE_DIR}/schemas/vda5050-3.0.1)
  set_tests_properties(integration_mosquitto_sim_robot PROPERTIES TIMEOUT 120)
endif()
