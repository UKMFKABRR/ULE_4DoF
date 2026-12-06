cmake_minimum_required(VERSION 3.8)
project(ule_python)

find_package(ament_cmake REQUIRED)

install(PROGRAMS ule_python/ule_demo.py ule_python/rehab_controller.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
