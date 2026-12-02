cmake_minimum_required(VERSION 3.10)
project(dynamic_gap)

# Default to Release unless a build type was explicitly selected.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

add_compile_options(-std=c++17)

#set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fopenmp")

set(CATKIN_PACKAGE_DEPENDENCIES
  base_local_planner
  pluginlib
  roscpp
  roslib
  rospy
  pedsim_msgs
  dynamic_reconfigure
  std_msgs
  geometry_msgs
  visualization_msgs
  message_runtime
)

set(CATKIN_BUILD_DEPENDENCIES
  ${CATKIN_PACKAGE_DEPENDENCIES}
  message_generation
)

find_package(catkin REQUIRED COMPONENTS
          ${CATKIN_BUILD_DEPENDENCIES}
        )

find_package(Boost REQUIRED COMPONENTS system)
find_package(Eigen3 REQUIRED)
find_package(OsqpEigen QUIET)
if(OsqpEigen_FOUND)
  add_compile_definitions(DGAP_HAVE_OSQP_EIGEN)
  set(DGAP_OSQP_LIBS OsqpEigen::OsqpEigen)
else()
  message(WARNING "OsqpEigen not found: building without the CBF QP solver (solveQpOsqp2D always fails, nominal command used)")
  set(DGAP_OSQP_LIBS "")
endif()

################################################
## Declare ROS dynamic reconfigure parameters ##
################################################

generate_dynamic_reconfigure_options(
  cfg/ControlParameters.cfg
  cfg/EstimationParameters.cfg
)

add_message_files(
  FILES
  GapPointObservation.msg
  GapVelocityPrediction.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

###################################
## catkin specific configuration ##
###################################

catkin_package(
  INCLUDE_DIRS 
    include
    ${EIGEN3_INCLUDE_DIRS}
    ${catkin_INCLUDE_DIRS}
  LIBRARIES 
    ${PROJECT_NAME}
  CATKIN_DEPENDS
    ${CATKIN_PACKAGE_DEPENDENCIES}
)

###########
## Build ##
###########

## Specify additional locations of header files
## Your package locations should be listed before other locations
include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${catkin_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}
  src/config/DynamicGapConfig.cpp
  src/gap_detection/GapDetector.cpp
  src/gap_association/Associator.cpp
  src/gap_association/GapPointAssociator.cpp
  src/gap_association/GapAssociator.cpp
  src/gap_estimation/PerfectEstimator.cpp
  src/gap_estimation/RotatingFrameCartesianKalmanFilter.cpp
  src/gap_feasibility/GapFeasibilityChecker.cpp
  src/gap_propagation/GapPropagator.cpp
  src/global_plan_management/GlobalPlanManager.cpp
  src/scan_processing/DynamicScanPropagator.cpp
  src/trajectory_generation/GapTrajectoryGenerator.cpp
  src/trajectory_generation/MppiControl.cpp
  src/trajectory_generation/MppiOptimizer.cpp
  src/trajectory_generation/MppiGapIntegration.cpp
  src/trajectory_generation/GoalApproach.cpp
  src/trajectory_generation/GoalApproachIntegration.cpp
  src/trajectory_generation/UngapTrajectoryGenerator.cpp
  src/trajectory_generation/GapManipulator.cpp
  src/trajectory_generation/GapGoalPlacer.cpp
  src/trajectory_evaluation/TrajectoryEvaluator.cpp
  src/trajectory_tracking/TrajectoryController.cpp
  src/ungap_feasibility/UngapFeasibilityChecker.cpp
  src/visualization/GapVisualizer.cpp
  src/visualization/GoalVisualizer.cpp
  src/visualization/AgentVisualizer.cpp
  src/visualization/TrajectoryVisualizer.cpp
  src/Planner.cpp
  src/DynamicGapPlanner.cpp
  src/TimeKeeper.cpp
  ) 

add_dependencies(${PROJECT_NAME}
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

catkin_install_python(PROGRAMS
  scripts/fmm_distance_node.py
  ml_gap_velocity/scripts/gru_gap_velocity_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

target_link_libraries(${PROJECT_NAME}
	${catkin_LIBRARIES}
	${PYTHON_LIBRARIES}
  ${DGAP_OSQP_LIBS}
  Eigen3::Eigen
)

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  add_rostest_gtest(test_mppi_control test/mppi_control.test test/test_mppi_control.cpp)
  catkin_add_gtest(test_mppi_optimizer test/test_mppi_optimizer.cpp)
  catkin_add_gtest(test_mppi_visualization test/test_mppi_visualization.cpp)
  catkin_add_gtest(test_goal_approach test/test_goal_approach.cpp)
  foreach(test_target test_mppi_control test_mppi_optimizer test_mppi_visualization test_goal_approach)
    if(TARGET ${test_target})
      target_link_libraries(${test_target} ${PROJECT_NAME} ${catkin_LIBRARIES} gtest_main)
    endif()
  endforeach()
  add_executable(mppi_multigap_demo test/mppi_multigap_demo.cpp)
  target_link_libraries(mppi_multigap_demo ${PROJECT_NAME} ${catkin_LIBRARIES})
endif()
