cmake_minimum_required(VERSION 3.14)
project(autoware_perception_rviz_plugin)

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
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Widgets)

set(OD_PLUGIN_LIB_SRC
  src/map/lanelet2_vector_map_display.cpp
  src/object_detection/detected_objects_display.cpp
  src/object_detection/tracked_objects_display.cpp
  src/object_detection/predicted_objects_display.cpp
  src/traffic_light/traffic_light_display.cpp
)

set(OD_PLUGIN_LIB_HEADERS
  include/autoware_perception_rviz_plugin/visibility_control.hpp
)
set(OD_PLUGIN_LIB_HEADERS_TO_WRAP
  include/autoware_perception_rviz_plugin/map/lanelet2_vector_map_display.hpp
  include/autoware_perception_rviz_plugin/object_detection/detected_objects_display.hpp
  include/autoware_perception_rviz_plugin/object_detection/tracked_objects_display.hpp
  include/autoware_perception_rviz_plugin/object_detection/predicted_objects_display.hpp
  include/autoware_perception_rviz_plugin/traffic_light/traffic_light_display.hpp
)

set(COMMON_HEADERS
  include/autoware_perception_rviz_plugin/object_detection/object_polygon_detail.hpp
  include/autoware_perception_rviz_plugin/object_detection/object_polygon_display_base.hpp
)

set(COMMON_SRC
  src/object_detection/object_polygon_detail.cpp
)

foreach(header "${OD_PLUGIN_LIB_HEADERS_TO_WRAP}")
  qt_wrap_cpp(OD_PLUGIN_LIB_HEADERS_MOC "${header}")
endforeach()

ament_auto_add_library(${PROJECT_NAME} SHARED
  ${COMMON_HEADERS}
  ${COMMON_SRC}
  ${OD_PLUGIN_LIB_HEADERS}
  ${OD_PLUGIN_LIB_HEADERS_MOC}
  ${OD_PLUGIN_LIB_SRC}
)
target_link_libraries(${PROJECT_NAME}
  rviz_common::rviz_common
  Qt${QT_VERSION_MAJOR}::Widgets
)
target_include_directories(${PROJECT_NAME} PRIVATE include)

# Settings to improve the build as suggested on https://github.com/ros2/rviz/blob/ros2/docs/plugin_development.md
target_compile_definitions(${PROJECT_NAME} PUBLIC "PLUGINLIB__DISABLE_BOOST_FUNCTIONS")
target_compile_definitions(${PROJECT_NAME} PRIVATE "OBJECT_DETECTION_PLUGINS_BUILDING_LIBRARY")

if(TARGET rviz_ogre_vendor::OgreMain)
  get_target_property(OGRE_INCLUDE_DIRS rviz_ogre_vendor::OgreMain INTERFACE_INCLUDE_DIRECTORIES)
  target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE ${OGRE_INCLUDE_DIRS})
endif()


# Export the plugin to be imported by rviz2
pluginlib_export_plugin_description_file(rviz_common plugins_description.xml)

autoware_ament_auto_package(
  INSTALL_TO_SHARE
  icons
  meshes
)
