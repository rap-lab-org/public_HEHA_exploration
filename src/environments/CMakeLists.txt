cmake_minimum_required(VERSION 3.8)
project(environments)

find_package(ament_cmake REQUIRED)

# The hall: the boxes of its Gazebo model, and the point cloud of its surfaces
install(DIRECTORY meshes DESTINATION share/${PROJECT_NAME})

ament_package()
