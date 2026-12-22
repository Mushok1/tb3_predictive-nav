cmake_minimum_required(VERSION 3.8)
project(tb3_predictive_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)

# C++ Nav2 Costmap2D plugin: expiring predicted obstacle layer
add_library(tb3_predictive_costmap_layer SHARED
  src/predicted_obstacles_layer.cpp
)
target_include_directories(tb3_predictive_costmap_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(tb3_predictive_costmap_layer
  rclcpp
  nav2_costmap_2d
  pluginlib
  sensor_msgs
)

pluginlib_export_plugin_description_file(nav2_costmap_2d predicted_layer_plugin.xml)

install(TARGETS tb3_predictive_costmap_layer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

# Python package + CLI executables
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  tb3_predictive_nav/goal_evaluator.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME goal_evaluator
)
install(PROGRAMS
  tb3_predictive_nav/moving_obstacles.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME moving_obstacles
)
install(PROGRAMS
  tb3_predictive_nav/obstacle_detector.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME obstacle_detector
)
install(PROGRAMS
  tb3_predictive_nav/obstacle_tracker.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME obstacle_tracker
)
install(PROGRAMS
  tb3_predictive_nav/eval_tracker_velocity.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME eval_tracker_velocity
)
install(PROGRAMS
  tb3_predictive_nav/obstacle_predictor.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME obstacle_predictor
)
install(PROGRAMS
  tb3_predictive_nav/test_ghost_expiry.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME test_ghost_expiry
)
install(PROGRAMS
  tb3_predictive_nav/predictive_safety_filter.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME predictive_safety_filter
)
install(PROGRAMS
  tb3_predictive_nav/rl_local_planner.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME rl_local_planner
)
install(PROGRAMS
  tb3_predictive_nav/keyboard_estop.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME keyboard_estop
)
install(PROGRAMS
  tb3_predictive_nav/vision_obstacle_fusion.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME vision_obstacle_fusion
)
install(PROGRAMS
  tb3_predictive_nav/estop.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME estop
)
install(PROGRAMS
  tb3_predictive_nav/carto_map_publisher.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME carto_map_publisher
)
install(PROGRAMS
  tb3_predictive_nav/wait_for_robot.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME wait_for_robot
)

# Launch, config, worlds, and maps
install(DIRECTORY launch config worlds maps
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(tb3_predictive_costmap_layer)
ament_export_dependencies(rclcpp nav2_costmap_2d pluginlib sensor_msgs)

ament_package()
