cmake_minimum_required(VERSION 3.8)
project(mpc_fundamental)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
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

add_executable(cpp_basic src/01.cpp_basics.cpp)
add_executable(eigen_basics src/02.eigen_basics.cpp)
add_executable(command_publisher src/03.command_publisher.cpp)
add_executable(controller src/03.controller.cpp)
add_executable(robot_simulator src/03.robot_simulator.cpp)
add_executable(dynamics_demo src/04.dynamics_demo.cpp)
add_executable(state_space src/05.state_space.cpp)
add_executable(pid_controller src/06.pid_controller.cpp)
add_executable(lqr_controller src/07.lqr_controller.cpp)
add_executable(optimal_control src/08.optimal_control.cpp)
add_executable(simple_mpc src/09.simple_mpc.cpp)
add_executable(ocs2_dynamics_demo src/10.ocs2_dynamics_demo.cpp)
add_executable(ocs2_cost_demo src/11.ocs2_cost_demo.cpp)
add_executable(ocs2_constraint_demo src/12.ocs2_constraint_demo.cpp)
add_executable(ocs2_ad_demo src/13.ocs2_ad_demo.cpp)
add_executable(ocs2_mpc_demo src/14.ocs2_mpc_demo.cpp)
add_executable(reference_demo src/15.reference_demo.cpp)
add_executable(async_mpc_demo src/16.async_mpc_demo.cpp)
add_executable(pendulum_mpc src/17.pendulum_mpc.cpp)
add_executable(pinocchio_demo src/18.pinocchio_demo.cpp)
add_executable(centroidal_demo src/19.centroidal_demo.cpp)
add_executable(gait_demo src/20.gait_demo.cpp)
add_executable(swing_demo src/21.swing_demo.cpp)
add_executable(contact_demo src/22.contact_demo.cpp)
add_executable(quadruped_mpc src/22.quadruped_mpc.cpp)
add_executable(wbc_demo src/23-24.wbc_demo.cpp)
add_executable(mvrgo_standing_mpc src/25.quadruped_mpc.cpp)

add_library(mpc_dynamics src/04.dynamics.cpp)

target_compile_features(cpp_basic PUBLIC cxx_std_17)
target_compile_features(mpc_dynamics PUBLIC cxx_std_17)
target_compile_features(async_mpc_demo PRIVATE cxx_std_17)
target_compile_features(pendulum_mpc PRIVATE cxx_std_17)
target_compile_features(pinocchio_demo PRIVATE cxx_std_17)
target_compile_features(centroidal_demo PRIVATE cxx_std_17)
target_compile_features(swing_demo PRIVATE cxx_std_17)
target_compile_features(quadruped_mpc PRIVATE cxx_std_17)
target_compile_features(wbc_demo PRIVATE cxx_std_17)
target_compile_features(contact_demo PRIVATE cxx_std_17)
target_compile_features(mvrgo_standing_mpc PRIVATE cxx_std_17)
target_include_directories(mvrgo_standing_mpc PRIVATE include)
target_link_libraries(mvrgo_standing_mpc PRIVATE pinocchio::pinocchio ament_index_cpp::ament_index_cpp)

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
target_include_directories(quadruped_mpc PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(wbc_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)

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
target_link_libraries(wbc_demo PRIVATE pinocchio::pinocchio Eigen3::Eigen ocs2_centroidal_model::ocs2_centroidal_model)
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
target_link_libraries(quadruped_mpc PRIVATE
    ocs2_core::ocs2_core
    ocs2_oc::ocs2_oc
    ocs2_mpc::ocs2_mpc
    ocs2_ddp::ocs2_ddp
    ocs2_centroidal_model::ocs2_centroidal_model
    ocs2_pinocchio_interface::ocs2_pinocchio_interface
    pinocchio::pinocchio
)

option(MPC_WITH_MUJOCO "Build the MVRGO MuJoCo standing demo" OFF)
if(MPC_WITH_MUJOCO)
  set(MPC_MUJOCO_ROOT "" CACHE PATH "Path to the MuJoCo C SDK")
  find_path(MPC_MUJOCO_INCLUDE_DIR mujoco/mujoco.h
    HINTS "${MPC_MUJOCO_ROOT}" ENV MUJOCO_ROOT PATH_SUFFIXES include)
  find_library(MPC_MUJOCO_LIBRARY NAMES mujoco
    HINTS "${MPC_MUJOCO_ROOT}" ENV MUJOCO_ROOT PATH_SUFFIXES lib lib64)
  if(NOT MPC_MUJOCO_INCLUDE_DIR OR NOT MPC_MUJOCO_LIBRARY)
    message(FATAL_ERROR "MuJoCo C SDK not found. Set MPC_MUJOCO_ROOT to the extracted SDK.")
  endif()

  add_executable(mvrgo_mujoco_mpc src/26.mvrgo_mujoco_mpc.cpp)
  target_compile_features(mvrgo_mujoco_mpc PRIVATE cxx_std_17)
  target_include_directories(mvrgo_mujoco_mpc PRIVATE include "${MPC_MUJOCO_INCLUDE_DIR}")
  target_link_libraries(mvrgo_mujoco_mpc PRIVATE Eigen3::Eigen
    ament_index_cpp::ament_index_cpp "${MPC_MUJOCO_LIBRARY}")
  set_target_properties(mvrgo_mujoco_mpc PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)
  find_package(glfw3 QUIET)
  if(TARGET glfw)
    target_link_libraries(mvrgo_mujoco_mpc PRIVATE glfw Threads::Threads)
    target_compile_definitions(mvrgo_mujoco_mpc PRIVATE MPC_MUJOCO_VIEWER)
  endif()
  install(TARGETS mvrgo_mujoco_mpc DESTINATION lib/${PROJECT_NAME})
endif()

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
  quadruped_mpc
  wbc_demo
  mvrgo_standing_mpc
  DESTINATION lib/${PROJECT_NAME}
)

# Install library
install(
  TARGETS mpc_dynamics
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

# Install headers
install(
  DIRECTORY include/
  DESTINATION include
)

# Install launch and learning guide
install(
  DIRECTORY launch docs
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
