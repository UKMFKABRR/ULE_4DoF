cmake_minimum_required(VERSION 3.8)
project(ule_assembly_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes rviz urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

# Let Gazebo resolve package://ule_assembly_description/meshes/... URIs
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")

ament_package()
