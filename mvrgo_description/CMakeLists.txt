cmake_minimum_required(VERSION 3.16)
project(mvrgo_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config meshes mujoco urdf usd xacro
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
