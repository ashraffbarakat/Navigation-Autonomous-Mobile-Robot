cmake_minimum_required(VERSION 3.8)
project(edges_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch maps config
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS src/wait_tf.py src/mission.py DESTINATION lib/${PROJECT_NAME})
find_package(Qt5 REQUIRED COMPONENTS Widgets)
find_package(pluginlib REQUIRED)
find_package(rviz_common REQUIRED)
find_package(rviz_default_plugins REQUIRED)
find_library(NAV2_RVIZ_LIBRARY nav2_rviz_plugins REQUIRED)
find_path(NAV2_RVIZ_INCLUDE nav2_rviz_plugins/goal_common.hpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
add_library(edges_goal_panel SHARED src/goal_panel.cpp)
target_include_directories(edges_goal_panel PRIVATE ${NAV2_RVIZ_INCLUDE})
ament_target_dependencies(edges_goal_panel rviz_common pluginlib geometry_msgs std_msgs)
target_link_libraries(edges_goal_panel Qt5::Widgets ${NAV2_RVIZ_LIBRARY})
pluginlib_export_plugin_description_file(rviz_common panels.xml)
install(TARGETS edges_goal_panel LIBRARY DESTINATION lib)
install(PROGRAMS src/session.py DESTINATION lib/${PROJECT_NAME})
ament_package()
