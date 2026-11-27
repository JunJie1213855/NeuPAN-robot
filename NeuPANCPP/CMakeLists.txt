cmake_minimum_required(VERSION 3.16)
project(neupan_cpp VERSION 0.1.0 LANGUAGES CXX)

option(NEUPAN_BUILD_ROS2 "Build the ROS 2 adapter" ON)

find_package(absl CONFIG REQUIRED)
find_package(Eigen3 3.4 CONFIG REQUIRED)
find_package(OsqpEigen CONFIG REQUIRED)
find_package(yaml-cpp CONFIG REQUIRED)

add_library(neupan_planner STATIC
  src/planner.cc
  src/nrmp.cc
  src/pan.cc
  src/dune.cc
  src/mlp.cc
  src/model_io.cc
  src/robot_model.cc
  src/reference_path.cc
)
add_library(neupan_cpp::planner ALIAS neupan_planner)
set_target_properties(neupan_planner PROPERTIES
  CXX_EXTENSIONS OFF
  EXPORT_NAME planner
  POSITION_INDEPENDENT_CODE ON
)
target_compile_features(neupan_planner PUBLIC cxx_std_20)
target_compile_options(neupan_planner PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(neupan_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/neupan_cpp>
)
target_link_libraries(neupan_planner PUBLIC
  absl::statusor Eigen3::Eigen OsqpEigen::OsqpEigen
  PRIVATE yaml-cpp
)
install(TARGETS neupan_planner EXPORT neupan_cpp_targets ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include/neupan_cpp FILES_MATCHING PATTERN "*.h")

if(NEUPAN_BUILD_ROS2)
  find_package(ament_cmake REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(tf2 REQUIRED)
  find_package(tf2_ros REQUIRED)

  add_executable(neupan_node ros/neupan_node.cc)
  set_target_properties(neupan_node PROPERTIES CXX_EXTENSIONS OFF)
  target_compile_options(neupan_node PRIVATE -Wall -Wextra -Wpedantic)
  target_link_libraries(neupan_node neupan_cpp::planner)
  ament_target_dependencies(neupan_node
    geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs tf2 tf2_ros
  )

  add_executable(astar_global_node ros/astar_global_node.cc)
  set_target_properties(astar_global_node PROPERTIES CXX_EXTENSIONS OFF)
  target_compile_features(astar_global_node PRIVATE cxx_std_20)
  ament_target_dependencies(astar_global_node
    geometry_msgs nav_msgs rclcpp tf2 tf2_ros
  )
  install(TARGETS neupan_node astar_global_node DESTINATION lib/${PROJECT_NAME})
  install(FILES models/burger.bin DESTINATION share/${PROJECT_NAME}/models)
  install(FILES config/burger.yaml DESTINATION share/${PROJECT_NAME}/config)
  install(FILES ros/launch/neupan.launch.py DESTINATION share/${PROJECT_NAME}/launch)
  install(FILES ros/rviz/neupan.rviz DESTINATION share/${PROJECT_NAME}/rviz)
  ament_export_targets(neupan_cpp_targets NAMESPACE neupan_cpp:: HAS_LIBRARY_TARGET)
  ament_export_dependencies(absl Eigen3 OsqpEigen yaml-cpp)
  ament_package()
endif()
