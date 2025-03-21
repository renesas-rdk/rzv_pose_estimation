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

# create target
set(TARGET_HAND_LMK_2D hand_landmark_2d)
add_executable(${TARGET_HAND_LMK_2D}
  src/hand_landmark_2d_node.cpp
)

# include directories
target_include_directories(${TARGET_HAND_LMK_2D} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(${TARGET_HAND_LMK_2D} PUBLIC
  $<BUILD_INTERFACE:/usr/include/renesas/opencv4>
)

# ROS2 dependencies
ament_target_dependencies(${TARGET_HAND_LMK_2D}
  rclcpp
  sensor_msgs
  geometry_msgs
  rzv_model
)

install(
  TARGETS ${TARGET_HAND_LMK_2D} EXPORT ${TARGET_HAND_LMK_2D}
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
ament_export_libraries(${TARGET_HAND_LMK_2D})
ament_export_targets(${TARGET_HAND_LMK_2D})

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
