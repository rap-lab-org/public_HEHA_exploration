cmake_minimum_required(VERSION 3.8)
project(planner)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11 REQUIRED)
find_package(rosidl_default_generators REQUIRED)
set(DEPENDENCIES geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs visualization_msgs)
foreach(dependency ${DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/VoxelGrid.msg msg/PlannerStatus.msg msg/RobotStatus.msg msg/FrontierStatus.msg
  DEPENDENCIES geometry_msgs std_msgs)
rosidl_get_typesupport_target(MESSAGES ${PROJECT_NAME} rosidl_typesupport_cpp)

add_executable(mapping_node src/mapping_node.cpp src/mapping.cpp)
target_compile_features(mapping_node PUBLIC cxx_std_17)
target_compile_options(mapping_node PRIVATE -Wall -Wextra)
target_include_directories(mapping_node PRIVATE include)
target_link_libraries(mapping_node Eigen3::Eigen OpenMP::OpenMP_CXX ${MESSAGES})
ament_target_dependencies(mapping_node nav_msgs rclcpp sensor_msgs)

add_executable(planner_node
  src/planner_node.cpp
  src/mapping.cpp
  src/terrain_analysis.cpp
  src/occupancy_map.cpp
  src/frontier_detection.cpp
  src/frontier_vertices.cpp
  src/path_planning.cpp
  src/local_planning.cpp
  src/global_planning.cpp)
target_compile_features(planner_node PUBLIC cxx_std_17)
target_compile_options(planner_node PRIVATE -Wall -Wextra)
target_include_directories(planner_node PRIVATE include)
target_link_libraries(planner_node Eigen3::Eigen OpenMP::OpenMP_CXX pybind11::embed Python3::Python ${MESSAGES})
ament_target_dependencies(planner_node ${DEPENDENCIES})

add_executable(waypoint_converter src/waypoint_converter.cpp)
target_compile_features(waypoint_converter PUBLIC cxx_std_17)
target_compile_options(waypoint_converter PRIVATE -Wall -Wextra)
target_link_libraries(waypoint_converter Eigen3::Eigen)
ament_target_dependencies(waypoint_converter geometry_msgs nav_msgs rclcpp)

find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Widgets)
add_library(planner_panel SHARED src/planner_panel.cpp include/planner_panel.hpp)
set_target_properties(planner_panel PROPERTIES AUTOMOC ON)
target_compile_features(planner_panel PUBLIC cxx_std_17)
target_compile_options(planner_panel PRIVATE -Wall -Wextra)
target_include_directories(planner_panel PRIVATE include)
target_link_libraries(planner_panel Qt5::Widgets ${MESSAGES})
ament_target_dependencies(planner_panel pluginlib rclcpp rviz_common)
pluginlib_export_plugin_description_file(rviz_common plugin_description.xml)

install(TARGETS mapping_node planner_node waypoint_converter DESTINATION lib/${PROJECT_NAME})
install(TARGETS planner_panel LIBRARY DESTINATION lib)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
