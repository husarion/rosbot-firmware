cmake_minimum_required(VERSION 3.16)
project(rosbot_mavlink_bridge LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# Headers live inside the package so bloom-release tarballs are
# self-contained (bloom archives only the package subtree).
set(MAVLINK_DIALECT_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/mavlink_dialect/rosbot")
if(NOT EXISTS "${MAVLINK_DIALECT_DIR}/mavlink.h")
  message(FATAL_ERROR
    "MAVLink dialect headers not found at ${MAVLINK_DIALECT_DIR}. "
    "Run `just mavgen` from the firmware repo root to regenerate them "
    "(see lib/mavlink/dialect/README.md).")
endif()

add_library(${PROJECT_NAME} SHARED
  src/bridge_node.cpp
  src/diagnostics_mapper.cpp
  src/emc_settings.cpp
  src/firmware_id_check.cpp
  src/transport/udp_transport.cpp
  src/transport/serial_transport.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
# Vendored mavgen output trips -Wpedantic (anonymous structs in MAVPACKED)
# and -Waddress-of-packed-member; treating it as SYSTEM masks both without
# loosening warnings on our own code.
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC
  ${MAVLINK_DIALECT_DIR}
)
target_link_libraries(${PROJECT_NAME}
  diagnostic_msgs::diagnostic_msgs rcl_interfaces::rcl_interfaces rclcpp::rclcpp sensor_msgs::sensor_msgs
  std_msgs::std_msgs std_srvs::std_srvs
)

add_executable(bridge_node src/main.cpp)
target_link_libraries(bridge_node ${PROJECT_NAME})
target_link_libraries(bridge_node rclcpp::rclcpp)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS bridge_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # mavgen output is vendored, not hand-authored — same rationale as the
  # SYSTEM include above. Uncrustify chokes on its MAVPACKED macros
  # entirely (do_source_file: Unmatched BRACE_OPEN), and cpplint/copyright
  # flag file after file for a style they never opted into.
  file(GLOB_RECURSE _mavlink_dialect_files
    "${CMAKE_CURRENT_SOURCE_DIR}/mavlink_dialect/*")
  set(AMENT_LINT_AUTO_FILE_EXCLUDE ${_mavlink_dialect_files})
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_boot_text test/test_boot_text.cpp)
  target_include_directories(test_boot_text PRIVATE include)
  ament_add_gtest(test_range_value test/test_range_value.cpp)
  target_include_directories(test_range_value PRIVATE include)
  ament_add_gtest(test_timesync_estimator test/test_timesync_estimator.cpp)
  target_include_directories(test_timesync_estimator PRIVATE include)
  ament_add_gtest(test_diagnostics_mapper test/test_diagnostics_mapper.cpp
    src/diagnostics_mapper.cpp)
  target_include_directories(test_diagnostics_mapper PRIVATE include)
  target_include_directories(test_diagnostics_mapper SYSTEM PRIVATE ${MAVLINK_DIALECT_DIR})
  target_link_libraries(test_diagnostics_mapper diagnostic_msgs::diagnostic_msgs)
  ament_add_gtest(test_udp_transport test/test_udp_transport.cpp
    src/transport/udp_transport.cpp)
  target_include_directories(test_udp_transport PRIVATE include)
  ament_add_gtest(test_firmware_id_check test/test_firmware_id_check.cpp
    src/firmware_id_check.cpp)
  target_include_directories(test_firmware_id_check PRIVATE include)
  target_link_libraries(test_firmware_id_check diagnostic_msgs::diagnostic_msgs)
  ament_add_gtest(test_emc_settings test/test_emc_settings.cpp)
  target_link_libraries(test_emc_settings ${PROJECT_NAME})
endif()

ament_package()
