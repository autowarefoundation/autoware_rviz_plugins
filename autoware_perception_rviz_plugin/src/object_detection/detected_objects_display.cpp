// Copyright 2021 Apex.AI, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// Co-developed by Tier IV, Inc. and Apex.AI, Inc.

#include "autoware_perception_rviz_plugin/object_detection/detected_objects_display.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autoware
{
namespace rviz_plugins
{
namespace object_detection
{
DetectedObjectsDisplay::DetectedObjectsDisplay() : ObjectPolygonDisplayBase("detected_objects")
{
}

std::vector<visualization_msgs::msg::Marker::SharedPtr> DetectedObjectsDisplay::create_markers(
  const DetectedObjects::ConstSharedPtr & msg)
{
  std::vector<Marker::SharedPtr> markers;
  for (const auto & object : msg->objects) {
    // Get markers for shape (supports single marker or wireframe+fill in Hologram 3D mode)
    const auto shape_markers = get_shape_marker_ptrs(
      object.shape, object.kinematics.pose_with_covariance.pose.position,
      object.kinematics.pose_with_covariance.pose.orientation, object.classification,
      get_line_width(),
      object.kinematics.orientation_availability ==
        autoware_perception_msgs::msg::DetectedObjectKinematics::AVAILABLE);
    for (const auto & shape_marker_ptr : shape_markers) {
      shape_marker_ptr->header = msg->header;
      markers.push_back(shape_marker_ptr);
    }

    auto mesh_marker = get_mesh_marker_ptr(
      object.shape, object.kinematics.pose_with_covariance.pose.position,
      object.kinematics.pose_with_covariance.pose.orientation, object.classification);
    if (mesh_marker) {
      auto mesh_marker_ptr = mesh_marker.value();
      mesh_marker_ptr->header = msg->header;
      markers.push_back(mesh_marker_ptr);
    }

    auto indicator_marker = get_indicator_marker_ptr(
      object.shape, object.kinematics.pose_with_covariance.pose.position,
      object.kinematics.pose_with_covariance.pose.orientation, object.classification);
    if (indicator_marker) {
      auto indicator_marker_ptr = indicator_marker.value();
      for (auto & marker : indicator_marker_ptr->markers) {
        marker.header = msg->header;
        markers.push_back(std::make_shared<Marker>(std::move(marker)));
      }
    }

    // Get marker for label
    auto label_marker = get_label_marker_ptr(
      object.kinematics.pose_with_covariance.pose.position,
      object.kinematics.pose_with_covariance.pose.orientation, object.classification);
    if (label_marker) {
      auto label_marker_ptr = label_marker.value();
      label_marker_ptr->header = msg->header;
      markers.push_back(label_marker_ptr);
    }

    // Get marker for pose covariance
    auto pose_with_covariance_marker =
      get_pose_covariance_marker_ptr(object.kinematics.pose_with_covariance);
    if (pose_with_covariance_marker) {
      auto marker_ptr = pose_with_covariance_marker.value();
      marker_ptr->header = msg->header;
      markers.push_back(marker_ptr);
    }

    // Get marker for yaw covariance
    auto yaw_covariance_marker = get_yaw_covariance_marker_ptr(
      object.kinematics.pose_with_covariance, object.shape.dimensions.x * 0.65,
      get_line_width() * 0.5);
    if (yaw_covariance_marker) {
      auto marker_ptr = yaw_covariance_marker.value();
      marker_ptr->header = msg->header;
      markers.push_back(marker_ptr);
    }

    // Get marker for existence probability
    geometry_msgs::msg::Point existence_probability_position;
    existence_probability_position.x = object.kinematics.pose_with_covariance.pose.position.x + 0.5;
    existence_probability_position.y = object.kinematics.pose_with_covariance.pose.position.y;
    existence_probability_position.z = object.kinematics.pose_with_covariance.pose.position.z + 0.5;
    const float existence_probability = object.existence_probability;
    auto existence_prob_marker = get_existence_probability_marker_ptr(
      existence_probability_position, object.kinematics.pose_with_covariance.pose.orientation,
      existence_probability, object.classification);
    if (existence_prob_marker) {
      auto existence_prob_marker_ptr = existence_prob_marker.value();
      existence_prob_marker_ptr->header = msg->header;
      markers.push_back(existence_prob_marker_ptr);
    }

    // Get marker for velocity text
    geometry_msgs::msg::Point vel_vis_position;
    vel_vis_position.x = object.kinematics.pose_with_covariance.pose.position.x - 0.5;
    vel_vis_position.y = object.kinematics.pose_with_covariance.pose.position.y;
    vel_vis_position.z = object.kinematics.pose_with_covariance.pose.position.z - 0.5;
    auto velocity_text_marker = get_velocity_text_marker_ptr(
      object.kinematics.twist_with_covariance.twist, vel_vis_position, object.classification);
    if (velocity_text_marker) {
      auto velocity_text_marker_ptr = velocity_text_marker.value();
      velocity_text_marker_ptr->header = msg->header;
      markers.push_back(velocity_text_marker_ptr);
    }

    // Get marker for twist
    auto twist_marker = get_twist_marker_ptr(
      object.kinematics.pose_with_covariance, object.kinematics.twist_with_covariance,
      get_line_width());
    if (twist_marker) {
      auto twist_marker_ptr = twist_marker.value();
      twist_marker_ptr->header = msg->header;
      markers.push_back(twist_marker_ptr);
    }

    // Get marker for twist covariance
    auto twist_covariance_marker = get_twist_covariance_marker_ptr(
      object.kinematics.pose_with_covariance, object.kinematics.twist_with_covariance);
    if (twist_covariance_marker) {
      auto marker_ptr = twist_covariance_marker.value();
      marker_ptr->header = msg->header;
      markers.push_back(marker_ptr);
    }

    // Get marker for yaw rate
    auto yaw_rate_marker = get_yaw_rate_marker_ptr(
      object.kinematics.pose_with_covariance, object.kinematics.twist_with_covariance,
      get_line_width() * 0.4);
    if (yaw_rate_marker) {
      auto marker_ptr = yaw_rate_marker.value();
      marker_ptr->header = msg->header;
      markers.push_back(marker_ptr);
    }

    // Get marker for yaw rate covariance
    auto yaw_rate_covariance_marker = get_yaw_rate_covariance_marker_ptr(
      object.kinematics.pose_with_covariance, object.kinematics.twist_with_covariance,
      get_line_width() * 0.3);
    if (yaw_rate_covariance_marker) {
      auto marker_ptr = yaw_rate_covariance_marker.value();
      marker_ptr->header = msg->header;
      markers.push_back(marker_ptr);
    }
  }

  std::unordered_map<std::string, int32_t> next_ids;
  for (const auto & marker : markers) {
    marker->id = next_ids[marker->ns]++;
  }

  return markers;
}

}  // namespace object_detection
}  // namespace rviz_plugins
}  // namespace autoware

// Export the plugin
#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(
  autoware::rviz_plugins::object_detection::DetectedObjectsDisplay, rviz_common::Display)
