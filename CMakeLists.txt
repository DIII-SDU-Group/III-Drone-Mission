cmake_minimum_required(VERSION 3.8)
project(iii_drone_mission)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++20
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# The runtime (SIM, HIL and the Pi's cross-build) is a Debug build, and GCC's
# default for it is -O0. Unoptimized, the nodes' own code (the rclcpp, Eigen
# and std templates instantiated here, the executor, the adapters) cost about
# as much CPU as the DDS traffic they handle: on 2026-12-14 the Pi's idle
# started stack took 42 % of its four cores, led by the mission executor and
# the maneuver controller (docs/build-and-environments.md). Debug builds keep
# their debug info and assertions (no NDEBUG) and are optimized: -O2, frame
# pointers kept for profiling (perf), and -ffp-contract=off so floating-point
# results stay those of the unoptimized build (no fused multiply-add on the
# Pi's ARM64).
option(III_DRONE_OPTIMIZE_DEBUG
  "Optimize Debug builds (-O2, debug info and assertions kept)" ON)
if(III_DRONE_OPTIMIZE_DEBUG AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(
    "$<$<AND:$<CONFIG:Debug>,$<COMPILE_LANGUAGE:CXX>>:-O2>"
    "$<$<AND:$<CONFIG:Debug>,$<COMPILE_LANGUAGE:CXX>>:-fno-omit-frame-pointer>"
    "$<$<AND:$<CONFIG:Debug>,$<COMPILE_LANGUAGE:CXX>>:-ffp-contract=off>"
  )
endif()

if(NOT DEFINED CMAKE_SUPPRESS_DEVELOPER_WARNINGS)
     set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS 1 CACHE INTERNAL "No dev warnings")
endif()

include(CTest)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(OpenSSL REQUIRED)

set(dependencies
  rclcpp
  rclcpp_lifecycle
  rclcpp_action
  ament_index_cpp

  builtin_interfaces
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  std_srvs

  px4_msgs
  px4_ros2_cpp

  tf2
  tf2_ros
  tf2_geometry_msgs
  
  iii_drone_core
  iii_drone_interfaces
  magnetic_charger_gripper_interfaces
  iii_drone_configuration

  behaviortree_cpp
  behaviortree_ros2

  dynmsg
)

# Loop through dependencies and issue find_package:
foreach(dep ${dependencies})
  find_package(${dep} REQUIRED)
endforeach()

# yaml-cpp: require system package to avoid vendored deprecation warnings.
find_package(yaml-cpp REQUIRED)

# Include dir
set(III_DRONE_MISSION_INCLUDE_DIRS
  "${PROJECT_SOURCE_DIR}/include"
)

# Library files:
set(III_DRONE_MISSION_HDRS
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/px4/modes/maneuver_mode.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/px4/control_mode_config.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/px4/control_mode_config_guard.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/px4/modes/mission_switch_mode.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/px4/modes/pending_activation_callback.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/px4/modes/mode_provider.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/px4/mode_executors/generic_mode_executor.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/px4/setpoints/trajectory_setpoint.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/port_types.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/behavior_node_registry.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/latest_message_subscription.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/powerline_geometry.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/powerline_estimate_gate.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/overview_origin_guard.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/maneuver_action_node.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/hover_maneuver_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/hover_by_object_maneuver_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/hover_on_cable_maneuver_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/fly_to_position_maneuver_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/follow_waypoint_path_maneuver_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/partition_point_queue_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/mission_origin_nodes.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/fly_to_object_maneuver_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/cable_landing_maneuver_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/cable_takeoff_maneuver_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/pl_mapper_command_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/gripper_command_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/update_powerline_overview_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/get_powerline_overview_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/get_pylon_overview_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/powerline_waypoint_provider_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/phase_waypoint_provider_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/mode_executor_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/log_message_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/runtime_intent_action_nodes.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/inspection_waypoint_progress_nodes.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/cable_charging_monitor_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/wait_for_px4_airborne_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/gripper_safety.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/gripper_safety_nodes.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/split_point_queue_action_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/action_nodes/inject_fault_action_node.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/condition_nodes/verify_gripper_closed_condition_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/condition_nodes/verify_powerline_detected_condition_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/condition_nodes/select_target_line_condition_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/condition_nodes/target_provider_condition_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/condition_nodes/store_current_state_condition_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/condition_nodes/publish_powerline_waypoints_condition_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/condition_nodes/get_gripper_alignment_yaw_condition_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/condition_nodes/verify_disarmed_condition_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/condition_nodes/maneuver_action_status_nodes.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/condition_nodes/battery_recharge_condition_node.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/condition_nodes/px4_battery_warning_condition_node.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/trees/tree_executor.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/behavior/trees/tree_provider.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/mission/mission_specification.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/mission/mission_catalog.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/mission/mission_selection.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/mission/profile_restrictions.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/mission/capabilities.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/mission/fault_injector.hpp"

  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/mission/mission_executor.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/mission/overview_gnss_persistence.hpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/mission/pylon_overview_provider_node/pylon_overview_provider_node.hpp"

)

set(III_DRONE_MISSION_SRCS
  "${PROJECT_SOURCE_DIR}/src/px4/modes/maneuver_mode.cpp"
  "${PROJECT_SOURCE_DIR}/src/px4/control_mode_config_guard.cpp"
  "${PROJECT_SOURCE_DIR}/src/px4/modes/mission_switch_mode.cpp"
  "${PROJECT_SOURCE_DIR}/src/px4/modes/mode_provider.cpp"

  "${PROJECT_SOURCE_DIR}/src/px4/mode_executors/generic_mode_executor.cpp"

  "${PROJECT_SOURCE_DIR}/src/px4/setpoints/trajectory_setpoint.cpp"

  "${PROJECT_SOURCE_DIR}/src/behavior/port_types.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/behavior_node_registry.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/powerline_geometry.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/powerline_corridor_frame.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/overview_origin_guard.cpp"

  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/maneuver_action_node.cpp"

  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/hover_maneuver_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/hover_by_object_maneuver_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/hover_on_cable_maneuver_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/fly_to_position_maneuver_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/follow_waypoint_path_maneuver_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/partition_point_queue_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/mission_origin_nodes.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/fly_to_object_maneuver_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/cable_landing_maneuver_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/cable_takeoff_maneuver_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/pl_mapper_command_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/gripper_command_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/update_powerline_overview_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/get_powerline_overview_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/get_pylon_overview_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/powerline_waypoint_provider_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/phase_waypoint_provider_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/mode_executor_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/log_message_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/runtime_intent_action_nodes.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/inspection_waypoint_progress_nodes.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/cable_charging_monitor_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/wait_for_px4_airborne_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/gripper_safety_nodes.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/split_point_queue_action_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/action_nodes/inject_fault_action_node.cpp"

  "${PROJECT_SOURCE_DIR}/src/behavior/condition_nodes/verify_gripper_closed_condition_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/condition_nodes/verify_powerline_detected_condition_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/condition_nodes/select_target_line_condition_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/condition_nodes/target_provider_condition_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/condition_nodes/store_current_state_condition_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/condition_nodes/publish_powerline_waypoints_condition_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/condition_nodes/get_gripper_alignment_yaw_condition_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/condition_nodes/verify_disarmed_condition_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/condition_nodes/maneuver_action_status_nodes.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/condition_nodes/battery_recharge_condition_node.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/condition_nodes/px4_battery_warning_condition_node.cpp"

  "${PROJECT_SOURCE_DIR}/src/behavior/trees/tree_executor.cpp"
  "${PROJECT_SOURCE_DIR}/src/behavior/trees/tree_provider.cpp"

  "${PROJECT_SOURCE_DIR}/src/mission/mission_specification.cpp"
  "${PROJECT_SOURCE_DIR}/src/mission/mission_catalog.cpp"
  "${PROJECT_SOURCE_DIR}/src/mission/mission_selection.cpp"
  "${PROJECT_SOURCE_DIR}/src/mission/heap_release.cpp"
  "${PROJECT_SOURCE_DIR}/src/mission/profile_restrictions.cpp"
  "${PROJECT_SOURCE_DIR}/src/mission/capabilities.cpp"
  "${PROJECT_SOURCE_DIR}/src/mission/fault_injector.cpp"

  "${PROJECT_SOURCE_DIR}/src/mission/mission_executor.cpp"
  "${PROJECT_SOURCE_DIR}/src/mission/mission_exit.cpp"
  "${PROJECT_SOURCE_DIR}/src/mission/overview_gnss_persistence.cpp"

)

include_directories(
  ${III_DRONE_MISSION_INCLUDE_DIRS}
)

# III-Drone-Mission-Lib:
add_library(iii_drone_mission_lib 
  SHARED
  ${III_DRONE_MISSION_HDRS}
  ${III_DRONE_MISSION_SRCS}
)

target_include_directories(iii_drone_mission_lib
  PUBLIC
  ${III_DRONE_MISSION_INCLUDE_DIRS}
)

target_link_libraries(iii_drone_mission_lib
  yaml-cpp
  OpenSSL::Crypto
)

ament_target_dependencies(iii_drone_mission_lib
  ${dependencies}
)

ament_export_libraries(iii_drone_mission_lib)
ament_export_include_directories(include)

install(TARGETS iii_drone_mission_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

add_executable(iii_behavior_node_contract_exporter
  "${PROJECT_SOURCE_DIR}/src/tools/behavior_node_contract_exporter.cpp"
)
target_link_libraries(iii_behavior_node_contract_exporter
  iii_drone_mission_lib
  OpenSSL::Crypto
)
# The exporter defines the node models the mission catalog is checked against,
# so it must load the Mission library it was just linked with. A RUNPATH yields
# to LD_LIBRARY_PATH, which a sourced workspace points at the previously
# installed library (stale ports); an RPATH is searched first.
target_link_options(iii_behavior_node_contract_exporter PRIVATE "LINKER:--disable-new-dtags")
ament_target_dependencies(iii_behavior_node_contract_exporter ${dependencies})

include("${PROJECT_SOURCE_DIR}/cmake/IIIRegisterMission.cmake")

# Missions are registered in config/mission_registrations.json, which
# iii deploy missions also reads to install missions on the Pi without a
# build. Editing it reconfigures the package.
iii_register_missions_from_json("${PROJECT_SOURCE_DIR}/config/mission_registrations.json")

set(III_MISSION_GENERATED_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated/mission_catalog")
set(III_MISSION_REGISTRATIONS "${III_MISSION_GENERATED_DIR}/registrations.tsv")
set(III_BEHAVIOR_NODE_CONTRACT "${III_MISSION_GENERATED_DIR}/behavior-node-contract.json")
set(III_BEHAVIOR_NODE_MODELS "${III_MISSION_GENERATED_DIR}/models.xml")
set(III_MISSION_LOCAL_CATALOG "${III_MISSION_GENERATED_DIR}/local/catalog.json")
set(III_MISSION_QUALIFIED_CATALOG "${III_MISSION_GENERATED_DIR}/qualified/catalog.json")
set(III_MISSION_FIELD_CANDIDATES_CATALOG "${III_MISSION_GENERATED_DIR}/field-candidates/catalog.json")

file(MAKE_DIRECTORY "${III_MISSION_GENERATED_DIR}")
iii_write_mission_registrations("${III_MISSION_REGISTRATIONS}")
file(GLOB_RECURSE III_MISSION_ASSET_SOURCES CONFIGURE_DEPENDS
  "${PROJECT_SOURCE_DIR}/mission_specification/*"
  "${PROJECT_SOURCE_DIR}/behavior_trees/*"
)
get_property(III_MISSION_REGISTRATION_SOURCES GLOBAL PROPERTY III_MISSION_REGISTRATION_SOURCES)
get_filename_component(III_INTERFACES_SHARE_DIR "${iii_drone_interfaces_DIR}/.." ABSOLUTE)
set(III_MISSION_INTERFACE_CONTRACTS
  "${III_INTERFACES_SHARE_DIR}/msg/MissionModeStatus.msg"
  "${III_INTERFACES_SHARE_DIR}/srv/GetMissionCatalog.srv"
  "${III_INTERFACES_SHARE_DIR}/srv/SelectMissionCatalogEntry.srv"
)
foreach(contract IN LISTS III_MISSION_INTERFACE_CONTRACTS)
  if(NOT EXISTS "${contract}")
    message(FATAL_ERROR "installed mission interface contract is missing: ${contract}")
  endif()
endforeach()

set(III_BEHAVIOR_EXPORTER_DEPENDENCIES iii_behavior_node_contract_exporter)
set(III_TARGET_EMULATOR_SOURCE "${PROJECT_SOURCE_DIR}/../../cc_ws/run-target-emulated.sh")
if(CMAKE_CROSSCOMPILING AND EXISTS "${III_TARGET_EMULATOR_SOURCE}")
  list(APPEND III_BEHAVIOR_EXPORTER_DEPENDENCIES "${III_TARGET_EMULATOR_SOURCE}")
endif()

add_custom_command(
  OUTPUT "${III_BEHAVIOR_NODE_CONTRACT}" "${III_BEHAVIOR_NODE_MODELS}"
  # Naming the executable target lets CMake prepend its
  # CROSSCOMPILING_EMULATOR.  Expanding TARGET_FILE here bypasses that
  # mechanism and makes ARM64 release builds hand the target binary directly
  # to the host's binfmt handler without the immutable target sysroot.
  COMMAND iii_behavior_node_contract_exporter
          "${III_BEHAVIOR_NODE_CONTRACT}"
          "${III_BEHAVIOR_NODE_MODELS}"
  DEPENDS ${III_BEHAVIOR_EXPORTER_DEPENDENCIES}
  COMMENT "Exporting authoritative behavior-node contract"
  VERBATIM
)

set(III_MISSION_CATALOG_COMMAND
  "${Python3_EXECUTABLE}" "${PROJECT_SOURCE_DIR}/iii_drone_mission/mission_catalog.py" generate
  --source-root "${PROJECT_SOURCE_DIR}"
  --registrations "${III_MISSION_REGISTRATIONS}"
  --node-contract "${III_BEHAVIOR_NODE_CONTRACT}"
  --runtime-contract "${PROJECT_SOURCE_DIR}/config/mission_runtime_contract.json"
  --models-xml "${III_BEHAVIOR_NODE_MODELS}"
  --local-output "${III_MISSION_GENERATED_DIR}/local"
  --qualified-output "${III_MISSION_GENERATED_DIR}/qualified"
  --field-candidates-output "${III_MISSION_GENERATED_DIR}/field-candidates"
)
set(III_MISSION_BUILD_CONTRACTS
  "${PROJECT_SOURCE_DIR}/CMakeLists.txt"
  "${PROJECT_SOURCE_DIR}/cmake/IIIRegisterMission.cmake"
  "${PROJECT_SOURCE_DIR}/iii_drone_mission/mission_catalog.py"
  "${PROJECT_SOURCE_DIR}/src/tools/behavior_node_contract_exporter.cpp"
  ${III_DRONE_MISSION_HDRS}
  ${III_DRONE_MISSION_SRCS}
)
foreach(contract IN LISTS III_MISSION_BUILD_CONTRACTS)
  list(APPEND III_MISSION_CATALOG_COMMAND --build-contract "${contract}")
endforeach()
foreach(contract IN LISTS III_MISSION_INTERFACE_CONTRACTS)
  list(APPEND III_MISSION_CATALOG_COMMAND --interface-contract "${contract}")
endforeach()

add_custom_command(
  OUTPUT
    "${III_MISSION_LOCAL_CATALOG}"
    "${III_MISSION_QUALIFIED_CATALOG}"
    "${III_MISSION_FIELD_CANDIDATES_CATALOG}"
  COMMAND ${III_MISSION_CATALOG_COMMAND}
  DEPENDS
    "${PROJECT_SOURCE_DIR}/iii_drone_mission/mission_catalog.py"
    "${PROJECT_SOURCE_DIR}/config/mission_runtime_contract.json"
    "${III_MISSION_REGISTRATIONS}"
    "${III_BEHAVIOR_NODE_CONTRACT}"
    "${III_BEHAVIOR_NODE_MODELS}"
    ${III_MISSION_REGISTRATION_SOURCES}
    ${III_MISSION_ASSET_SOURCES}
    ${III_MISSION_INTERFACE_CONTRACTS}
    ${III_MISSION_BUILD_CONTRACTS}
  COMMENT "Generating and validating immutable mission catalogs"
  VERBATIM
)

add_custom_target(iii_drone_mission_catalog ALL
  DEPENDS
    "${III_MISSION_LOCAL_CATALOG}"
    "${III_MISSION_QUALIFIED_CATALOG}"
    "${III_MISSION_FIELD_CANDIDATES_CATALOG}"
)

install(DIRECTORY "${III_MISSION_GENERATED_DIR}/local/"
  DESTINATION "share/${PROJECT_NAME}/mission_catalog"
)
install(DIRECTORY "${III_MISSION_GENERATED_DIR}/qualified/"
  DESTINATION "share/${PROJECT_NAME}/mission_catalog_variants/qualified"
)
install(DIRECTORY "${III_MISSION_GENERATED_DIR}/field-candidates/"
  DESTINATION "share/${PROJECT_NAME}/mission_catalog_variants/field-candidates"
)
install(FILES
  "${PROJECT_SOURCE_DIR}/config/mission_runtime_contract.json"
  "${PROJECT_SOURCE_DIR}/cmake/IIIRegisterMission.cmake"
  DESTINATION "share/${PROJECT_NAME}"
)
# iii deploy missions regenerates the catalog off the Pi against the node
# contract of the binary installed there, so the contract ships with it.
install(FILES
  "${III_BEHAVIOR_NODE_CONTRACT}"
  "${PROJECT_SOURCE_DIR}/config/mission_registrations.json"
  DESTINATION "share/${PROJECT_NAME}"
)

# Executables:
function(custom_cpp_target target_name target_sources)
  # Loop over optional arguments and add to target sources:
  foreach(arg ${ARGN})
    list(APPEND target_sources "${arg}")
  endforeach()

  # Print target sources:
  message(STATUS "Target sources for ${target_name}:")
  foreach(source ${target_sources})
    message(STATUS "  ${source}")
  endforeach()

  add_executable(${target_name}
    "${target_sources}"
  )

  add_dependencies(${target_name}
    iii_drone_mission_lib
  )

  target_include_directories(${target_name}
    PUBLIC
    "${III_DRONE_MISSION_INCLUDE_DIRS}"
  )

  target_link_libraries(${target_name}
    iii_drone_mission_lib
  )

  ament_target_dependencies(${target_name}
    ${dependencies}
  )

  target_link_libraries(${target_name} "${cpp_typesupport_target}")

  install(TARGETS ${target_name}
    DESTINATION lib/${PROJECT_NAME}
  )

endfunction()

# custom_cpp_target(px4_mode_test
#   "${PROJECT_SOURCE_DIR}/src/px4_mode_test.cpp"
# )

custom_cpp_target(mission_executor
  "${PROJECT_SOURCE_DIR}/src/mission/mission_executor_node/mission_executor_node.cpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/mission/mission_executor_node/mission_executor_node.hpp"
)

custom_cpp_target(powerline_overview_provider
  "${PROJECT_SOURCE_DIR}/src/mission/powerline_overview_provider_node/powerline_overview_provider_node.cpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/mission/powerline_overview_provider_node/powerline_overview_provider_node.hpp"
)

custom_cpp_target(pylon_overview_provider
  "${PROJECT_SOURCE_DIR}/src/mission/pylon_overview_provider_node/pylon_overview_provider_node.cpp"
  "${PROJECT_SOURCE_DIR}/include/iii_drone_mission/mission/pylon_overview_provider_node/pylon_overview_provider_node.hpp"
)

custom_cpp_target(custom_operation
  "${PROJECT_SOURCE_DIR}/src/operations/custom_operation_node.cpp"
)

# III's arming authority (docs/runtime-launch-and-node-graph.md): its own
# small library and executable, so the boot-time process carries no behavior
# trees and its sources stay out of the mission catalog's build contract.
set(III_ARMING_AUTHORITY_DEPENDENCIES rclcpp px4_msgs px4_ros2_cpp iii_drone_interfaces)
add_library(iii_drone_arming_authority_lib SHARED
  "${PROJECT_SOURCE_DIR}/src/arming/arming_hold_registry.cpp"
  "${PROJECT_SOURCE_DIR}/src/arming/arming_authority.cpp"
  "${PROJECT_SOURCE_DIR}/src/arming/arming_hold_client.cpp"
)
target_include_directories(iii_drone_arming_authority_lib PUBLIC
  "$<BUILD_INTERFACE:${PROJECT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>"
)
ament_target_dependencies(iii_drone_arming_authority_lib ${III_ARMING_AUTHORITY_DEPENDENCIES})
install(TARGETS iii_drone_arming_authority_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_libraries(iii_drone_arming_authority_lib)

add_executable(arming_authority "${PROJECT_SOURCE_DIR}/src/arming/arming_authority_node.cpp")
target_link_libraries(arming_authority iii_drone_arming_authority_lib)
ament_target_dependencies(arming_authority ${III_ARMING_AUTHORITY_DEPENDENCIES})
install(TARGETS arming_authority DESTINATION lib/${PROJECT_NAME})
# Mission selection holds arming through the authority's client
# (arming_hold_client.hpp) while it is applied.
target_link_libraries(mission_executor iii_drone_arming_authority_lib)

############
# Install ##
############
# Install Python modules
ament_python_install_package(${PROJECT_NAME})
# Export information to downstream packages
ament_export_dependencies(${dependencies})

# Install header files
install(DIRECTORY 
  "${PROJECT_SOURCE_DIR}/include/"
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  # Each test gets its own ROS domain: tests that serve the same services or
  # topics (e.g. /control/trajectory_generator/compute_reference_trajectory)
  # otherwise answer each other when ctest runs them in parallel. Unlike
  # ament_add_ros_isolated_gtest, the runner also isolates when ROS_DOMAIN_ID
  # is inherited (the devcontainer exports ROS_DOMAIN_ID=0) and never picks a
  # live SIM/HIL domain.
  find_package(ament_cmake_ros REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  function(iii_drone_mission_add_isolated_gtest target)
    ament_add_gtest("${target}"
      RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/test/ros_domain_isolated_runner.py"
      ${ARGN}
    )
  endfunction()

  ament_add_pytest_test(iii_drone_mission_catalog_test
    test/test_mission_catalog.py
    PYTHON_EXECUTABLE "${Python3_EXECUTABLE}"
  )

  ament_add_pytest_test(iii_drone_corridor_waypoint_trees_test
    test/test_corridor_waypoint_trees.py
    PYTHON_EXECUTABLE "${Python3_EXECUTABLE}"
  )

  ament_add_pytest_test(iii_drone_arming_authority_isolation_test
    test/test_arming_authority_isolation.py
    PYTHON_EXECUTABLE "${Python3_EXECUTABLE}"
  )

  ament_add_pytest_test(iii_drone_gripper_safety_tree_lint_test
    test/test_gripper_safety_tree_lint.py
    PYTHON_EXECUTABLE "${Python3_EXECUTABLE}"
  )

  # The workspace logging lint (docs/logging-conventions.md).
  ament_add_pytest_test(iii_drone_mission_logging_lint_test
    test/test_logging_lint.py
    PYTHON_EXECUTABLE "${Python3_EXECUTABLE}"
  )

  # Lifecycle publishers are checked with is_activated() before publishing.
  ament_add_pytest_test(iii_drone_mission_lifecycle_publish_guard_test
    test/test_lifecycle_publish_guard.py
    PYTHON_EXECUTABLE "${Python3_EXECUTABLE}"
  )

  iii_drone_mission_add_isolated_gtest(iii_drone_mission_specification_test
    test/mission_specification_test.cpp
  )

  iii_drone_mission_add_isolated_gtest(iii_drone_behavior_node_registry_test
    test/behavior_node_registry_test.cpp
  )

  iii_drone_mission_add_isolated_gtest(iii_drone_waypoint_corridor_partition_test
    test/waypoint_corridor_partition_test.cpp
  )

  iii_drone_mission_add_isolated_gtest(iii_drone_top_crossing_clearance_test
    test/top_crossing_clearance_test.cpp
  )

  iii_drone_mission_add_isolated_gtest(iii_drone_corridor_frame_stability_test
    test/corridor_frame_stability_test.cpp
  )

  iii_drone_mission_add_isolated_gtest(iii_drone_corridor_inspection_route_test
    test/corridor_inspection_route_test.cpp
  )

  iii_drone_mission_add_isolated_gtest(iii_drone_cable_axis_yaw_settler_test
    test/cable_axis_yaw_settler_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_cable_charging_blackboard_test
    test/cable_charging_blackboard_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_latest_message_subscription_test
    test/latest_message_subscription_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_mission_sim_time_test
    test/sim_time_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_wait_for_px4_airborne_test
    test/wait_for_px4_airborne_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_verify_gripper_closed_test
    test/verify_gripper_closed_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_pending_activation_callback_test
    test/pending_activation_callback_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_completion_report_test
    test/completion_report_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_runtime_intent_buffer_test
    test/runtime_intent_buffer_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_maneuver_action_node_handoff_test
    test/maneuver_action_node_handoff_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_custom_operation_identity_test
    test/custom_operation_identity_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_overview_gnss_persistence_test
    test/overview_gnss_persistence_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_overview_origin_guard_test
    test/overview_origin_guard_test.cpp
  )
  # The providers' sources without their main(): node-level tests.
  iii_drone_mission_add_isolated_gtest(iii_drone_overview_provider_node_test
    test/overview_provider_node_test.cpp
    src/mission/powerline_overview_provider_node/powerline_overview_provider_node.cpp
    src/mission/pylon_overview_provider_node/pylon_overview_provider_node.cpp
    TIMEOUT 120
    ENV GTEST_FILTER=-*CyclesLeaveNoThreadUnderLoad
  )
  # N94: the providers' activate/deactivate cycles load every CPU themselves:
  # the same binary, only those cases, labelled timing (run alone, last).
  if(TARGET iii_drone_overview_provider_node_test)
    ament_add_gtest_test(iii_drone_overview_provider_node_test
      TEST_NAME iii_drone_overview_provider_lifecycle_cycles_test
      RUNNER "${CMAKE_CURRENT_SOURCE_DIR}/test/ros_domain_isolated_runner.py"
      TIMEOUT 600
      ENV GTEST_FILTER=*CyclesLeaveNoThreadUnderLoad
    )
    set_property(TEST iii_drone_overview_provider_lifecycle_cycles_test APPEND PROPERTY LABELS timing)
  endif()
  iii_drone_mission_add_isolated_gtest(iii_drone_mission_exit_test
    test/mission_exit_test.cpp
  )
  # Custom Operation arguments: a nested target_transform reaches the goal.
  iii_drone_mission_add_isolated_gtest(iii_drone_mission_operation_args_test
    test/operation_args_test.cpp
  )

  # The Custom Operation's error_code from Core's reason codes.
  iii_drone_mission_add_isolated_gtest(iii_drone_mission_operation_failure_test
    test/operation_failure_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_mission_reactivation_test
    test/mission_reactivation_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_literal_waypoints_test
    test/literal_waypoints_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_profile_restrictions_test
    test/profile_restrictions_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_opti_track_missions_test
    test/opti_track_missions_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_field_missions_test
    test/field_missions_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_mission_capabilities_test
    test/mission_capabilities_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_stick_takeover_test
    test/stick_takeover_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_takeoff_altitude_test
    test/takeoff_altitude_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_handoff_failsafe_deferral_test
    test/handoff_failsafe_deferral_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_control_mode_config_test
    test/control_mode_config_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_executor_activation_test
    test/executor_activation_test.cpp
  )

  iii_drone_mission_add_isolated_gtest(iii_drone_mode_registration_watchdog_test
    test/mode_registration_watchdog_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_mission_switch_mode_test
    test/mission_switch_mode_test.cpp
  )

  iii_drone_mission_add_isolated_gtest(iii_drone_arming_hold_registry_test
    test/arming_hold_registry_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_arming_authority_test
    test/arming_authority_test.cpp
    TIMEOUT 120
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_arming_hold_client_test
    test/arming_hold_client_test.cpp
    TIMEOUT 120
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_mission_selection_test
    test/mission_selection_test.cpp
    TIMEOUT 120
  )
  # ROS-free: the helper alone, so the test measures only its own allocations.
  ament_add_gtest(iii_drone_heap_release_test
    test/heap_release_test.cpp
    src/mission/heap_release.cpp
    TIMEOUT 60
  )

  iii_drone_mission_add_isolated_gtest(iii_drone_fault_injection_test
    test/fault_injection_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_fault_missions_test
    test/fault_missions_test.cpp
  )
  iii_drone_mission_add_isolated_gtest(iii_drone_cable_gripper_safety_test
    test/cable_gripper_safety_test.cpp
    TIMEOUT 180
  )

  if(TARGET iii_drone_mission_specification_test)
    target_include_directories(iii_drone_mission_specification_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_mission_specification_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_mission_specification_test ${dependencies})
  endif()
  if(TARGET iii_drone_behavior_node_registry_test)
    target_include_directories(iii_drone_behavior_node_registry_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_behavior_node_registry_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_behavior_node_registry_test ${dependencies})
  endif()
  if(TARGET iii_drone_waypoint_corridor_partition_test)
    target_include_directories(iii_drone_waypoint_corridor_partition_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_waypoint_corridor_partition_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_waypoint_corridor_partition_test ${dependencies})
  endif()
  if(TARGET iii_drone_top_crossing_clearance_test)
    target_include_directories(iii_drone_top_crossing_clearance_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_top_crossing_clearance_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_top_crossing_clearance_test ${dependencies})
  endif()
  if(TARGET iii_drone_corridor_frame_stability_test)
    target_include_directories(iii_drone_corridor_frame_stability_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_corridor_frame_stability_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_corridor_frame_stability_test ${dependencies})
  endif()

  if(TARGET iii_drone_corridor_inspection_route_test)
    target_include_directories(iii_drone_corridor_inspection_route_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_corridor_inspection_route_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_corridor_inspection_route_test ${dependencies})
  endif()
  if(TARGET iii_drone_overview_gnss_persistence_test)
    target_include_directories(iii_drone_overview_gnss_persistence_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_overview_gnss_persistence_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_overview_gnss_persistence_test ${dependencies})
  endif()
  foreach(overview_test iii_drone_overview_origin_guard_test iii_drone_overview_provider_node_test)
    if(TARGET ${overview_test})
      target_include_directories(${overview_test} PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
      target_link_libraries(${overview_test} iii_drone_mission_lib)
      ament_target_dependencies(${overview_test} ${dependencies})
    endif()
  endforeach()
  if(TARGET iii_drone_overview_provider_node_test)
    target_compile_definitions(iii_drone_overview_provider_node_test PRIVATE III_OVERVIEW_PROVIDER_NO_MAIN)
  endif()

  if(TARGET iii_drone_cable_axis_yaw_settler_test)
    target_include_directories(iii_drone_cable_axis_yaw_settler_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_cable_axis_yaw_settler_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_cable_axis_yaw_settler_test ${dependencies})
  endif()
  if(TARGET iii_drone_cable_charging_blackboard_test)
    target_include_directories(iii_drone_cable_charging_blackboard_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_cable_charging_blackboard_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_cable_charging_blackboard_test ${dependencies})
  endif()
  if(TARGET iii_drone_mission_sim_time_test)
    target_include_directories(iii_drone_mission_sim_time_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_mission_sim_time_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_mission_sim_time_test ${dependencies})
  endif()
  if(TARGET iii_drone_latest_message_subscription_test)
    target_include_directories(iii_drone_latest_message_subscription_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_latest_message_subscription_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_latest_message_subscription_test ${dependencies})
  endif()
  if(TARGET iii_drone_wait_for_px4_airborne_test)
    target_include_directories(iii_drone_wait_for_px4_airborne_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_wait_for_px4_airborne_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_wait_for_px4_airborne_test ${dependencies})
  endif()
  if(TARGET iii_drone_verify_gripper_closed_test)
    target_include_directories(iii_drone_verify_gripper_closed_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_verify_gripper_closed_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_verify_gripper_closed_test ${dependencies})
  endif()
  if(TARGET iii_drone_pending_activation_callback_test)
    target_include_directories(iii_drone_pending_activation_callback_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
  endif()
  if(TARGET iii_drone_completion_report_test)
    target_include_directories(iii_drone_completion_report_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
  endif()
  if(TARGET iii_drone_runtime_intent_buffer_test)
    target_include_directories(iii_drone_runtime_intent_buffer_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    ament_target_dependencies(iii_drone_runtime_intent_buffer_test builtin_interfaces)
  endif()
  if(TARGET iii_drone_maneuver_action_node_handoff_test)
    target_include_directories(iii_drone_maneuver_action_node_handoff_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_maneuver_action_node_handoff_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_maneuver_action_node_handoff_test ${dependencies})
  endif()
  if(TARGET iii_drone_mission_operation_failure_test)
    target_include_directories(iii_drone_mission_operation_failure_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    ament_target_dependencies(iii_drone_mission_operation_failure_test ${dependencies})
  endif()
  if(TARGET iii_drone_mission_operation_args_test)
    target_include_directories(iii_drone_mission_operation_args_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_mission_operation_args_test iii_drone_mission_lib yaml-cpp)
    ament_target_dependencies(iii_drone_mission_operation_args_test ${dependencies})
  endif()
  if(TARGET iii_drone_mission_exit_test)
    target_include_directories(iii_drone_mission_exit_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_mission_exit_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_mission_exit_test ${dependencies})
  endif()
  if(TARGET iii_drone_mission_reactivation_test)
    target_include_directories(iii_drone_mission_reactivation_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_mission_reactivation_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_mission_reactivation_test ${dependencies})
  endif()
  if(TARGET iii_drone_custom_operation_identity_test)
    target_include_directories(iii_drone_custom_operation_identity_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_custom_operation_identity_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_custom_operation_identity_test ${dependencies})
  endif()
  if(TARGET iii_drone_literal_waypoints_test)
    target_include_directories(iii_drone_literal_waypoints_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_literal_waypoints_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_literal_waypoints_test ${dependencies})
  endif()
  if(TARGET iii_drone_profile_restrictions_test)
    target_include_directories(iii_drone_profile_restrictions_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_profile_restrictions_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_profile_restrictions_test ${dependencies})
  endif()
  if(TARGET iii_drone_opti_track_missions_test)
    target_include_directories(iii_drone_opti_track_missions_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_opti_track_missions_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_opti_track_missions_test ${dependencies})
  endif()
  if(TARGET iii_drone_field_missions_test)
    target_include_directories(iii_drone_field_missions_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_field_missions_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_field_missions_test ${dependencies})
  endif()
  if(TARGET iii_drone_mission_capabilities_test)
    target_include_directories(iii_drone_mission_capabilities_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_mission_capabilities_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_mission_capabilities_test ${dependencies})
  endif()
  if(TARGET iii_drone_stick_takeover_test)
    target_include_directories(iii_drone_stick_takeover_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
  endif()
  if(TARGET iii_drone_takeoff_altitude_test)
    target_include_directories(iii_drone_takeoff_altitude_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
  endif()
  if(TARGET iii_drone_handoff_failsafe_deferral_test)
    target_include_directories(iii_drone_handoff_failsafe_deferral_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    ament_target_dependencies(iii_drone_handoff_failsafe_deferral_test px4_msgs)
  endif()
  if(TARGET iii_drone_control_mode_config_test)
    target_include_directories(iii_drone_control_mode_config_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_control_mode_config_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_control_mode_config_test ${dependencies})
  endif()
  if(TARGET iii_drone_executor_activation_test)
    target_include_directories(iii_drone_executor_activation_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_executor_activation_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_executor_activation_test ${dependencies})
  endif()

  if(TARGET iii_drone_mission_switch_mode_test)
    target_include_directories(iii_drone_mission_switch_mode_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_mission_switch_mode_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_mission_switch_mode_test ${dependencies})
  endif()

  foreach(arming_test iii_drone_arming_hold_registry_test iii_drone_arming_authority_test iii_drone_arming_hold_client_test)
    if(TARGET ${arming_test})
      target_link_libraries(${arming_test} iii_drone_arming_authority_lib)
      ament_target_dependencies(${arming_test} ${III_ARMING_AUTHORITY_DEPENDENCIES})
    endif()
  endforeach()
  if(TARGET iii_drone_heap_release_test)
    target_include_directories(iii_drone_heap_release_test PRIVATE "${PROJECT_SOURCE_DIR}/include")
  endif()
  if(TARGET iii_drone_mission_selection_test)
    target_include_directories(iii_drone_mission_selection_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_mission_selection_test iii_drone_mission_lib iii_drone_arming_authority_lib)
    ament_target_dependencies(iii_drone_mission_selection_test ${dependencies})
  endif()
  if(TARGET iii_drone_fault_injection_test)
    target_include_directories(iii_drone_fault_injection_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_fault_injection_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_fault_injection_test ${dependencies})
  endif()
  if(TARGET iii_drone_fault_missions_test)
    target_include_directories(iii_drone_fault_missions_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_fault_missions_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_fault_missions_test ${dependencies})
  endif()
  if(TARGET iii_drone_cable_gripper_safety_test)
    target_include_directories(iii_drone_cable_gripper_safety_test PRIVATE ${III_DRONE_MISSION_INCLUDE_DIRS})
    target_link_libraries(iii_drone_cable_gripper_safety_test iii_drone_mission_lib)
    ament_target_dependencies(iii_drone_cable_gripper_safety_test ${dependencies})
    # The trees no installed mission uses (reach_cable_tree_simple.xml).
    target_compile_definitions(iii_drone_cable_gripper_safety_test PRIVATE
      III_MISSION_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
  endif()
endif()

ament_package()
