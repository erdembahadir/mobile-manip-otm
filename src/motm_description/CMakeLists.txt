cmake_minimum_required(VERSION 3.8)
project(motm_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config scripts DESTINATION share/${PROJECT_NAME})

# Make Gazebo resolve package://motm_description/... (and, with --merge-install,
# package://tm_description/...) through GZ_SIM_RESOURCE_PATH.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/motm_description.dsv.in")

ament_package()
