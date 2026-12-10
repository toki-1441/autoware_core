cmake_minimum_required(VERSION 3.14)
project(autoware_vehicle_info_utils)

find_package(autoware_cmake REQUIRED)
autoware_package()

ament_auto_add_library(vehicle_info_utils SHARED
  src/vehicle_info.cpp
  src/vehicle_info_utils.cpp
  src/vehicle_kinematics.cpp
  src/vehicle_model.cpp
)

if(BUILD_TESTING)
  file(GLOB_RECURSE test_files test/**/*.cpp)

  # A private ament prefix lets pluginlib discover a build-only test library.
  set(test_plugin_prefix "${CMAKE_CURRENT_BINARY_DIR}/test_plugins")
  set(test_plugin_share "${test_plugin_prefix}/share/vehicle_model_test_plugins")
  file(MAKE_DIRECTORY "${test_plugin_prefix}/share/ament_index/resource_index/packages")
  file(WRITE "${test_plugin_prefix}/share/ament_index/resource_index/packages/vehicle_model_test_plugins" "")
  file(MAKE_DIRECTORY "${test_plugin_share}")
  file(WRITE "${test_plugin_share}/package.xml" "<package><name>vehicle_model_test_plugins</name></package>")
  configure_file(test/vehicle_model_plugins.xml "${test_plugin_share}/plugins.xml" COPYONLY)
  add_library(vehicle_model_test_plugin SHARED test/vehicle_model_test_plugin.cpp)
  target_link_libraries(vehicle_model_test_plugin vehicle_info_utils)
  set_target_properties(vehicle_model_test_plugin PROPERTIES
    LIBRARY_OUTPUT_DIRECTORY "${test_plugin_prefix}/lib")
  ament_add_ros_isolated_gtest(test_vehicle_model_node test/test_vehicle_model_node.cpp
    APPEND_ENV AMENT_PREFIX_PATH=${test_plugin_prefix})
  target_include_directories(test_vehicle_model_node PRIVATE src)
  target_compile_definitions(test_vehicle_model_node PRIVATE
    TEST_PLUGIN_XML="${test_plugin_share}/plugins.xml")
  target_link_libraries(test_vehicle_model_node vehicle_info_utils)
  add_dependencies(test_vehicle_model_node vehicle_model_test_plugin)

  ament_add_gtest(test_vehicle_model_plugin test/test_vehicle_model_plugin.cpp
    APPEND_ENV AMENT_PREFIX_PATH=${test_plugin_prefix})
  target_compile_definitions(test_vehicle_model_plugin PRIVATE
    TEST_PLUGIN_XML="${test_plugin_share}/plugins.xml")
  target_link_libraries(test_vehicle_model_plugin vehicle_info_utils)
  add_dependencies(test_vehicle_model_plugin vehicle_model_test_plugin)

  ament_add_ros_isolated_gtest(test_${PROJECT_NAME} test/test_vehicle_info_utils.cpp)

  target_link_libraries(test_${PROJECT_NAME}
    vehicle_info_utils
    ament_index_cpp::ament_index_cpp
  )

  # Pure (no-ROS) unit tests for the vehicle_info free functions and VehicleInfo methods.
  ament_auto_add_gtest(test_vehicle_info
    test/test_vehicle_info.cpp
    test/test_vehicle_kinematics.cpp
    test/test_vehicle_model.cpp
  )

  target_link_libraries(test_vehicle_info
    vehicle_info_utils
  )
endif()

install(PROGRAMS
  scripts/min_turning_radius_calculator.py
  DESTINATION lib/${PROJECT_NAME}
)

autoware_ament_auto_package(
  USE_SCOPED_HEADER_INSTALL_DIR
  INSTALL_TO_SHARE
    config
    launch
)
