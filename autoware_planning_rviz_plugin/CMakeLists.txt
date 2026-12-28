cmake_minimum_required(VERSION 3.14)
project(autoware_planning_rviz_plugin)

find_package(autoware_cmake REQUIRED)
find_package(Boost REQUIRED COMPONENTS date_time)
autoware_package()

# rviz_common 15.1.8 changed the time arguments of update() from float to std::chrono::nanoseconds.
if(rviz_common_VERSION VERSION_GREATER_EQUAL 15.1.8)
  add_compile_definitions(RVIZ_COMMON_CHRONO_UPDATE)
endif()

# Use the Qt version of rviz_common. RViz cannot load a plugin built with another Qt version.
if(Qt6_FOUND)
  set(QT_VERSION_MAJOR 6)
else()
  set(QT_VERSION_MAJOR 5)
endif()
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Widgets)
set(QT_LIBRARIES Qt${QT_VERSION_MAJOR}::Widgets)
set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)
add_definitions(-DQT_NO_KEYWORDS)
find_package(Eigen3 REQUIRED)

include_directories(
  SYSTEM
    ${EIGEN3_INCLUDE_DIR}
)

ament_auto_add_library(autoware_planning_rviz_plugin SHARED
  # path point
  include/autoware_planning_rviz_plugin/path/display_base.hpp
  include/autoware_planning_rviz_plugin/path/display.hpp
  src/path/display.cpp
  # candidate trajectories
  include/autoware_planning_rviz_plugin/candidate_trajectories/display_base.hpp
  src/candidate_trajectories/display_base.cpp
  include/autoware_planning_rviz_plugin/candidate_trajectories/candidate_trajectories_display.hpp
  src/candidate_trajectories/candidate_trajectories_display.cpp
  include/autoware_planning_rviz_plugin/candidate_trajectories/scored_candidate_trajectories_display.hpp
  src/candidate_trajectories/scored_candidate_trajectories_display.cpp
  # common utilities
  include/autoware_planning_rviz_plugin/common/color_utils.hpp
  src/common/color_utils.cpp
  # footprint
  include/autoware_planning_rviz_plugin/pose_with_uuid_stamped/display.hpp
  src/pose_with_uuid_stamped/display.cpp
  include/autoware_planning_rviz_plugin/mission_checkpoint/mission_checkpoint.hpp
  src/mission_checkpoint/mission_checkpoint.cpp
  include/autoware_planning_rviz_plugin/mission_route_goal/mission_route_goal_display.hpp
  src/mission_route_goal/mission_route_goal_display.cpp
  src/tools/max_velocity.cpp
)

target_link_libraries(autoware_planning_rviz_plugin
  ${QT_LIBRARIES}
)

if(TARGET rviz_ogre_vendor::OgreMain)
  get_target_property(OGRE_INCLUDE_DIRS rviz_ogre_vendor::OgreMain INTERFACE_INCLUDE_DIRECTORIES)
  target_include_directories(autoware_planning_rviz_plugin SYSTEM PRIVATE ${OGRE_INCLUDE_DIRS})
endif()

# Export the plugin to be imported by rviz2
pluginlib_export_plugin_description_file(rviz_common plugins/plugin_description.xml)

autoware_ament_auto_package(
  INSTALL_TO_SHARE
  icons
  plugins
)
