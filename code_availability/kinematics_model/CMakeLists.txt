cmake_minimum_required(VERSION 2.8.3)
project(kinematics_model)
add_compile_options(-std=c++11)

find_package(Eigen3 REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  roscpp
  visualization_msgs
  tf
  roslib
  std_msgs
  message_generation
  interactive_markers
  nav_msgs
  sensor_msgs
  geometry_msgs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp roslib message_runtime std_msgs
  LIBRARIES kinematics_model
)

include_directories(${EIGEN3_INCLUDE_DIR})
add_definitions(${EIGEN_DEFINITIONS})

include_directories(include)
include_directories(${catkin_INCLUDE_DIRS})

# --- PCC Kinematics Library ---
add_library(pcc_kinematics
  src/pcc_kinematics.cpp
)
target_link_libraries(pcc_kinematics ${catkin_LIBRARIES})

# --- AET Joint Simulator ---
add_executable(aet_joint_simulator
  src/aet_joint_simulator.cpp
)
target_link_libraries(aet_joint_simulator
  pcc_kinematics
  ${catkin_LIBRARIES}
)

# --- Keyboard Teleop ---
add_executable(teleop_keyboard
  src/teleop_keyboard.cpp
)
target_link_libraries(teleop_keyboard
  ${catkin_LIBRARIES}
)

# --- Original model visualization (kept for reference) ---
add_executable(model_visualization
  src/model_visualization.cpp
)
target_link_libraries(model_visualization
  pcc_kinematics
  ${catkin_LIBRARIES}
)

# --- Install rules (required for roslaunch to find files) ---
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
install(DIRECTORY urdf/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/urdf
)
install(DIRECTORY rviz/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/rviz
)
install(TARGETS pcc_kinematics aet_joint_simulator teleop_keyboard model_visualization
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
