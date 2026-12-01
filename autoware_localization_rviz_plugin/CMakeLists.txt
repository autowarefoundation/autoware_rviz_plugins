cmake_minimum_required(VERSION 3.14)
project(autoware_localization_rviz_plugin)

find_package(autoware_cmake REQUIRED)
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

ament_auto_add_library(${PROJECT_NAME} SHARED
  src/pose_history/pose_history_display.hpp
  src/pose_history/pose_history_display.cpp
  src/pose_history_footprint/display.hpp
  src/pose_history_footprint/display.cpp
  src/pose_with_covariance_history/pose_with_covariance_history_display.hpp
  src/pose_with_covariance_history/pose_with_covariance_history_display.cpp
  src/colored_pose_with_covariance_history/colored_pose_with_covariance_history_display.hpp
  src/colored_pose_with_covariance_history/colored_pose_with_covariance_history_display.cpp
)

target_link_libraries(${PROJECT_NAME}
  ${QT_LIBRARIES}
)

# Export the plugin to be imported by rviz2
pluginlib_export_plugin_description_file(rviz_common plugins/plugin_description.xml)

ament_auto_package(
  INSTALL_TO_SHARE
  icons
  plugins
)
