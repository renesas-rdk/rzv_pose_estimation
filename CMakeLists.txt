cmake_minimum_required(VERSION 3.8)
project(rzv_pose_estimation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rzv_model REQUIRED)
find_package(rzv_mediapipe REQUIRED)
find_package(rzv_hrnetv2 REQUIRED)
find_package(rzv_rtmpose REQUIRED)
find_package(rzv_yolox REQUIRED)
find_package(renesas_model_utils_ros2 REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(diagnostic_msgs REQUIRED)

# create target
set(TARGET_HAND_LMK hand_landmark_estimation)
add_executable(${TARGET_HAND_LMK}
  src/hand_landmark_estimation_node.cpp
)

# include directories
target_include_directories(${TARGET_HAND_LMK} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(${TARGET_HAND_LMK} PUBLIC
  $<BUILD_INTERFACE:/usr/include/renesas/opencv4>
  $<BUILD_INTERFACE:$ENV{TVM_ROOT}/3rdparty/spdlog/include>
)

# ROS2 dependencies
ament_target_dependencies(${TARGET_HAND_LMK}
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  diagnostic_msgs
  rzv_model
  rzv_mediapipe
  rzv_hrnetv2
  rzv_rtmpose
  rzv_yolox
  renesas_model_utils_ros2
)

# Component library (shared library for composable nodes)
set(TARGET_HAND_LMK_COMPONENT hand_landmark_estimation_component)
add_library(${TARGET_HAND_LMK_COMPONENT} SHARED
  src/hand_landmark_estimation_node.cpp
)
target_compile_definitions(${TARGET_HAND_LMK_COMPONENT} PRIVATE RZV_COMPOSABLE_BUILD)
target_include_directories(${TARGET_HAND_LMK_COMPONENT} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(${TARGET_HAND_LMK_COMPONENT} PUBLIC
  $<BUILD_INTERFACE:/usr/include/renesas/opencv4>
  $<BUILD_INTERFACE:$ENV{TVM_ROOT}/3rdparty/spdlog/include>
)
ament_target_dependencies(${TARGET_HAND_LMK_COMPONENT}
  rclcpp
  rclcpp_components
  sensor_msgs
  geometry_msgs
  diagnostic_msgs
  rzv_model
  rzv_mediapipe
  rzv_hrnetv2
  rzv_rtmpose
  rzv_yolox
  renesas_model_utils_ros2
)
rclcpp_components_register_nodes(${TARGET_HAND_LMK_COMPONENT}
  "rzv_pose_estimation::HandLandmarkEstimation"
)

install(
  TARGETS ${TARGET_HAND_LMK} EXPORT ${TARGET_HAND_LMK}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS ${TARGET_HAND_LMK_COMPONENT} EXPORT ${TARGET_HAND_LMK_COMPONENT}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include/
)

# Install config files
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(${TARGET_HAND_LMK})
ament_export_targets(${TARGET_HAND_LMK})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
