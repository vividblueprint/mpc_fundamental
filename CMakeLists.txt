cmake_minimum_required(VERSION 3.8)
project(mpc_fundamental)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(ocs2_core REQUIRED)
find_package(ocs2_oc REQUIRED)
find_package(ocs2_mpc REQUIRED)
find_package(ocs2_ddp REQUIRED)
find_package(Threads REQUIRED)
find_package(pinocchio REQUIRED)
find_package(ocs2_centroidal_model REQUIRED)
find_package(ocs2_pinocchio_interface REQUIRED)

add_executable(eigen_basics src/eigen_basics.cpp)
add_executable(cpp_basic src/cpp_basics.cpp)
add_executable(command_publisher src/command_publisher.cpp)
add_executable(controller src/controller.cpp)
add_executable(robot_simulator src/robot_simulator.cpp)
add_executable(dynamics_demo src/dynamics_demo.cpp)
add_executable(state_space src/state_space.cpp)
add_executable(pid_controller src/pid_controller.cpp)
add_executable(lqr_controller src/lqr_controller.cpp)
add_executable(optimal_control src/optimal_control.cpp)
add_executable(simple_mpc src/simple_mpc.cpp)
add_executable(ocs2_dynamics_demo src/ocs2_dynamics_demo.cpp)
add_executable(ocs2_cost_demo src/ocs2_cost_demo.cpp)
add_executable(ocs2_constraint_demo src/ocs2_constraint_demo.cpp)
add_executable(ocs2_ad_demo src/ocs2_ad_demo.cpp)
add_executable(ocs2_mpc_demo src/ocs2_mpc_demo.cpp)
add_executable(reference_demo src/reference_demo.cpp)
add_executable(async_mpc_demo src/async_mpc_demo.cpp)
add_executable(pendulum_mpc src/pendulum_mpc.cpp)
add_executable(pinocchio_demo src/pinocchio_demo.cpp)
add_executable(centroidal_demo src/centroidal_demo.cpp)
add_executable(gait_demo src/gait_demo.cpp)
add_executable(swing_demo src/swing_demo.cpp)
add_executable(contact_demo src/contact_demo.cpp)

add_library(mpc_dynamics src/dynamics.cpp)

target_compile_features(cpp_basic PUBLIC cxx_std_17)
target_compile_features(mpc_dynamics PUBLIC cxx_std_17)
target_compile_features(async_mpc_demo PRIVATE cxx_std_17)
target_compile_features(pendulum_mpc PRIVATE cxx_std_17)
target_compile_features(pinocchio_demo PRIVATE cxx_std_17)
target_compile_features(centroidal_demo PRIVATE cxx_std_17)
target_compile_features(swing_demo PRIVATE cxx_std_17)

ament_target_dependencies(command_publisher rclcpp std_msgs)
ament_target_dependencies(controller rclcpp std_msgs)
ament_target_dependencies(robot_simulator rclcpp std_msgs)

target_include_directories(
  mpc_dynamics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(ocs2_dynamics_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(ocs2_cost_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(ocs2_constraint_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(ocs2_ad_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(ocs2_mpc_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(reference_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(async_mpc_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(pendulum_mpc PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(centroidal_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(gait_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(swing_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(contact_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

target_link_libraries(eigen_basics Eigen3::Eigen)
target_link_libraries(robot_simulator Eigen3::Eigen)
target_link_libraries(mpc_dynamics PUBLIC Eigen3::Eigen)
target_link_libraries(dynamics_demo PRIVATE mpc_dynamics)
target_link_libraries(state_space PRIVATE mpc_dynamics)
target_link_libraries(pid_controller PUBLIC Eigen3::Eigen)
target_link_libraries(lqr_controller PUBLIC Eigen3::Eigen)
target_link_libraries(optimal_control PUBLIC Eigen3::Eigen)
target_link_libraries(simple_mpc PUBLIC Eigen3::Eigen)
target_link_libraries(pinocchio_demo PRIVATE pinocchio::pinocchio Eigen3::Eigen)
target_link_libraries(ocs2_dynamics_demo PRIVATE ocs2_core::ocs2_core)
target_link_libraries(ocs2_cost_demo PRIVATE ocs2_core::ocs2_core)
target_link_libraries(ocs2_constraint_demo PRIVATE ocs2_core::ocs2_core)
target_link_libraries(ocs2_ad_demo PRIVATE ocs2_core::ocs2_core)
target_link_libraries(reference_demo PRIVATE ocs2_core::ocs2_core)
target_link_libraries(gait_demo PRIVATE ocs2_core::ocs2_core)
target_link_libraries(swing_demo PRIVATE Eigen3::Eigen)
target_link_libraries(ocs2_mpc_demo PRIVATE 
  ocs2_core::ocs2_core
  ocs2_oc::ocs2_oc
  ocs2_mpc::ocs2_mpc
  ocs2_ddp::ocs2_ddp
)
target_link_libraries(async_mpc_demo PRIVATE
  ocs2_core::ocs2_core
  ocs2_oc::ocs2_oc
  ocs2_mpc::ocs2_mpc
  ocs2_ddp::ocs2_ddp
  Threads::Threads
)
target_link_libraries(pendulum_mpc PRIVATE
    ocs2_core::ocs2_core
    ocs2_oc::ocs2_oc
    ocs2_mpc::ocs2_mpc
    ocs2_ddp::ocs2_ddp
)
target_link_libraries(centroidal_demo PRIVATE
    ocs2_core::ocs2_core
    ocs2_centroidal_model::ocs2_centroidal_model
    ocs2_pinocchio_interface::ocs2_pinocchio_interface
)
target_link_libraries(contact_demo PRIVATE
    ocs2_core::ocs2_core
    ocs2_oc::ocs2_oc
)

# Install library
install(
  TARGETS mpc_dynamics
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

# Install executable
install(
  TARGETS 
  cpp_basic
  eigen_basics
  command_publisher
  controller
  robot_simulator
  dynamics_demo
  state_space
  pid_controller
  lqr_controller
  optimal_control
  simple_mpc
  ocs2_dynamics_demo
  ocs2_cost_demo
  ocs2_constraint_demo
  ocs2_ad_demo
  ocs2_mpc_demo
  reference_demo
  async_mpc_demo
  pendulum_mpc
  pinocchio_demo
  centroidal_demo
  gait_demo
  swing_demo
  contact_demo
  DESTINATION lib/${PROJECT_NAME}
)

# Install headers
install(
  DIRECTORY include/
  DESTINATION include
)

# Install launch
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
