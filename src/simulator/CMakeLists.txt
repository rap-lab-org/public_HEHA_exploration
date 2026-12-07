cmake_minimum_required(VERSION 3.8)
project(simulator)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)
set(DEPENDENCIES geometry_msgs nav_msgs rclcpp sensor_msgs tf2_msgs)
foreach(dependency ${DEPENDENCIES})
  find_package(${dependency} REQUIRED)
endforeach()

add_executable(robot_sim src/robot_sim.cpp)
target_compile_features(robot_sim PUBLIC cxx_std_17)
target_compile_options(robot_sim PRIVATE -Wall -Wextra)
target_link_libraries(robot_sim Eigen3::Eigen OpenMP::OpenMP_CXX)
ament_target_dependencies(robot_sim ${DEPENDENCIES})

install(TARGETS robot_sim DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/collision_log.py scripts/environment_cloud.py scripts/show_robots.py scripts/tf_merge.py
  scripts/trajectory.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
