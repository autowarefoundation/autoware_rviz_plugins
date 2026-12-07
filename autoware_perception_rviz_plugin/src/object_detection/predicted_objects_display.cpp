// Copyright 2020 Tier IV, Inc.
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

#include "autoware_perception_rviz_plugin/object_detection/predicted_objects_display.hpp"

#include <algorithm>
#include <cmath>
#include <memory>
#include <numeric>
#include <set>
#include <vector>

namespace autoware
{
namespace rviz_plugins
{
namespace object_detection
{
PredictedObjectsDisplay::PredictedObjectsDisplay()
: ObjectPolygonDisplayBase("predicted_objects"),
  m_offset_property{"Display Offset", 0, "Visualize steps in predicted path", this}
{
  // A single background thread builds the markers off the RViz render thread.
  worker_thread_ = std::thread(&PredictedObjectsDisplay::workerThread, this);
}

void PredictedObjectsDisplay::workerThread()
{
  // Wait for the latest message, build its markers off the render thread, and hand them back to
  // update(). Only the most recent message is kept, so bursts collapse to the newest frame.
  while (true) {
    PredictedObjects::ConstSharedPtr current_msg;
    {
      std::unique_lock<std::mutex> lock(mutex);
      condition.wait(lock, [this] { return msg != nullptr || should_terminate; });
      if (should_terminate) {
        return;
      }
      current_msg = msg;
      msg.reset();
    }

    auto tmp_markers = createMarkers(current_msg);

    std::unique_lock<std::mutex> lock(mutex);
    markers = tmp_markers;
  }
}

std::vector<visualization_msgs::msg::Marker::SharedPtr> PredictedObjectsDisplay::createMarkers(
  PredictedObjects::ConstSharedPtr msg)
{
  update_id_map(msg);

  std::vector<visualization_msgs::msg::Marker::SharedPtr> markers;

  for (const auto & object : msg->objects) {
    auto object_pose = &(object.kinematics.initial_pose_with_covariance.pose);
    if (m_offset_property.getInt() > 0) {
      // get best confidence path
      auto best_path = std::max_element(
        object.kinematics.predicted_paths.begin(), object.kinematics.predicted_paths.end(),
        [](const auto & a, const auto & b) { return a.confidence < b.confidence; });
      if (best_path != object.kinematics.predicted_paths.end() && !best_path->path.empty()) {
        // clamp offset
        auto offset =
          std::min(static_cast<size_t>(m_offset_property.getInt()), best_path->path.size() - 1);
        // get offset pose
        object_pose = &(best_path->path.at(offset));
      }
    }
    // Get markers for shape (supports single marker or wireframe+fill in Hologram 3D mode)
    const auto shape_markers = get_shape_marker_ptrs(
      object.shape, object_pose->position, object_pose->orientation, object.classification,
      get_line_width(), true);
    int32_t shape_sub_idx = 0;
    for (const auto & marker_ptr : shape_markers) {
      marker_ptr->header = msg->header;
      marker_ptr->id = uuid_to_marker_id(object.object_id) + shape_sub_idx * 1000000;
      ++shape_sub_idx;
      markers.push_back(marker_ptr);
    }

    auto mesh_marker = get_mesh_marker_ptr(
      object.shape, object_pose->position, object_pose->orientation, object.classification);
    if (mesh_marker) {
      auto mesh_marker_ptr = mesh_marker.value();
      mesh_marker_ptr->header = msg->header;
      mesh_marker_ptr->id = uuid_to_marker_id(object.object_id);
      markers.push_back(mesh_marker_ptr);
    }

    // Get marker for label
    auto label_marker =
      get_label_marker_ptr(object_pose->position, object_pose->orientation, object.classification);
    if (label_marker) {
      auto marker_ptr = label_marker.value();
      marker_ptr->header = msg->header;
      marker_ptr->id = uuid_to_marker_id(object.object_id);
      markers.push_back(marker_ptr);
    }

    // Get marker for id
    geometry_msgs::msg::Point uuid_vis_position;
    uuid_vis_position.x = object_pose->position.x - 0.5;
    uuid_vis_position.y = object_pose->position.y;
    uuid_vis_position.z = object_pose->position.z - 0.5;

    auto id_marker =
      get_uuid_marker_ptr(object.object_id, uuid_vis_position, object.classification);
    if (id_marker) {
      auto id_marker_ptr = id_marker.value();
      id_marker_ptr->header = msg->header;
      id_marker_ptr->id = uuid_to_marker_id(object.object_id);
      markers.push_back(id_marker_ptr);
    }

    // Get marker for pose covariance
    auto pose_with_covariance_marker =
      get_pose_covariance_marker_ptr(object.kinematics.initial_pose_with_covariance);
    if (pose_with_covariance_marker) {
      auto marker_ptr = pose_with_covariance_marker.value();
      marker_ptr->header = msg->header;
      marker_ptr->id = uuid_to_marker_id(object.object_id);
      markers.push_back(marker_ptr);
    }

    // Get marker for yaw covariance
    auto yaw_covariance_marker = get_yaw_covariance_marker_ptr(
      object.kinematics.initial_pose_with_covariance, object.shape.dimensions.x * 0.65,
      get_line_width() * 0.5);
    if (yaw_covariance_marker) {
      auto marker_ptr = yaw_covariance_marker.value();
      marker_ptr->header = msg->header;
      marker_ptr->id = uuid_to_marker_id(object.object_id);
      markers.push_back(marker_ptr);
    }

    // Get marker for existence probability
    geometry_msgs::msg::Point existence_probability_position;
    existence_probability_position.x = object_pose->position.x + 0.5;
    existence_probability_position.y = object_pose->position.y;
    existence_probability_position.z = object_pose->position.z + 0.5;
    const float existence_probability = object.existence_probability;
    auto existence_prob_marker = get_existence_probability_marker_ptr(
      existence_probability_position, object_pose->orientation, existence_probability,
      object.classification);
    if (existence_prob_marker) {
      auto existence_prob_marker_ptr = existence_prob_marker.value();
      existence_prob_marker_ptr->header = msg->header;
      existence_prob_marker_ptr->id = uuid_to_marker_id(object.object_id);
      markers.push_back(existence_prob_marker_ptr);
    }
    // Get marker for velocity text
    geometry_msgs::msg::Point vel_vis_position;
    vel_vis_position.x = uuid_vis_position.x - 0.5;
    vel_vis_position.y = uuid_vis_position.y;
    vel_vis_position.z = uuid_vis_position.z - 0.5;
    auto velocity_text_marker = get_velocity_text_marker_ptr(
      object.kinematics.initial_twist_with_covariance.twist, vel_vis_position,
      object.classification);
    if (velocity_text_marker) {
      auto velocity_text_marker_ptr = velocity_text_marker.value();
      velocity_text_marker_ptr->header = msg->header;
      velocity_text_marker_ptr->id = uuid_to_marker_id(object.object_id);
      markers.push_back(velocity_text_marker_ptr);
    }

    // Get marker for acceleration text
    geometry_msgs::msg::Point acc_vis_position;
    acc_vis_position.x = uuid_vis_position.x - 1.0;
    acc_vis_position.y = uuid_vis_position.y;
    acc_vis_position.z = uuid_vis_position.z - 1.0;
    auto acceleration_text_marker = get_acceleration_text_marker_ptr(
      object.kinematics.initial_acceleration_with_covariance.accel, acc_vis_position,
      object.classification);
    if (acceleration_text_marker) {
      auto acceleration_text_marker_ptr = acceleration_text_marker.value();
      acceleration_text_marker_ptr->header = msg->header;
      acceleration_text_marker_ptr->id = uuid_to_marker_id(object.object_id);
      markers.push_back(acceleration_text_marker_ptr);
    }

    // Get marker for twist
    auto twist_marker = get_twist_marker_ptr(
      object.kinematics.initial_pose_with_covariance,
      object.kinematics.initial_twist_with_covariance, get_line_width());
    if (twist_marker) {
      auto twist_marker_ptr = twist_marker.value();
      twist_marker_ptr->header = msg->header;
      twist_marker_ptr->id = uuid_to_marker_id(object.object_id);
      markers.push_back(twist_marker_ptr);
    }

    // Get marker for twist covariance
    auto twist_covariance_marker = get_twist_covariance_marker_ptr(
      object.kinematics.initial_pose_with_covariance,
      object.kinematics.initial_twist_with_covariance);
    if (twist_covariance_marker) {
      auto marker_ptr = twist_covariance_marker.value();
      marker_ptr->header = msg->header;
      marker_ptr->id = uuid_to_marker_id(object.object_id);
      markers.push_back(marker_ptr);
    }

    // Get marker for yaw rate
    auto yaw_rate_marker = get_yaw_rate_marker_ptr(
      object.kinematics.initial_pose_with_covariance,
      object.kinematics.initial_twist_with_covariance, get_line_width() * 0.4);
    if (yaw_rate_marker) {
      auto marker_ptr = yaw_rate_marker.value();
      marker_ptr->header = msg->header;
      marker_ptr->id = uuid_to_marker_id(object.object_id);
      markers.push_back(marker_ptr);
    }

    // Get marker for yaw rate covariance
    auto yaw_rate_covariance_marker = get_yaw_rate_covariance_marker_ptr(
      object.kinematics.initial_pose_with_covariance,
      object.kinematics.initial_twist_with_covariance, get_line_width() * 0.3);
    if (yaw_rate_covariance_marker) {
      auto marker_ptr = yaw_rate_covariance_marker.value();
      marker_ptr->header = msg->header;
      marker_ptr->id = uuid_to_marker_id(object.object_id);
      markers.push_back(marker_ptr);
    }

    // Add marker for each candidate path
    int32_t path_count = 0;
    if (is_hologram_path_style()) {
      const auto & paths = object.kinematics.predicted_paths;
      float max_conf = 1e-4F;
      for (const auto & p : paths) {
        max_conf = std::max(max_conf, p.confidence);
      }
      const float min_conf = get_path_min_confidence();
      const auto class_color = get_color_rgba(object.classification);

      for (const auto & predicted_path : paths) {
        if (predicted_path.path.size() < 2 || predicted_path.confidence < min_conf) {
          continue;
        }
        const float rel_conf = std::clamp(predicted_path.confidence / max_conf, 0.0F, 1.0F);
        auto predicted_path_marker = get_hologram_predicted_path_marker_ptr(
          object.shape, predicted_path, class_color, rel_conf);
        if (predicted_path_marker) {
          auto predicted_path_marker_ptr = predicted_path_marker.value();
          predicted_path_marker_ptr->header = msg->header;
          predicted_path_marker_ptr->id =
            uuid_to_marker_id(object.object_id) + path_count * PATH_ID_CONSTANT;
          path_count++;
          markers.push_back(predicted_path_marker_ptr);
        }
      }
    } else {
      for (const auto & predicted_path : object.kinematics.predicted_paths) {
        // Get marker for predicted path
        auto predicted_path_marker =
          get_predicted_path_marker_ptr(object.object_id, object.shape, predicted_path);
        if (predicted_path_marker) {
          auto predicted_path_marker_ptr = predicted_path_marker.value();
          predicted_path_marker_ptr->header = msg->header;
          predicted_path_marker_ptr->id =
            uuid_to_marker_id(object.object_id) + path_count * PATH_ID_CONSTANT;
          path_count++;
          markers.push_back(predicted_path_marker_ptr);
        }
      }
    }

    // Add bounding box footprint marker for each candidate path
    path_count = 0;
    for (const auto & predicted_path : object.kinematics.predicted_paths) {
      auto predicted_path_footprint_marker =
        get_predicted_path_footprint_marker_ptr(object.object_id, object.shape, predicted_path);
      if (predicted_path_footprint_marker) {
        auto predicted_path_footprint_marker_ptr = predicted_path_footprint_marker.value();
        predicted_path_footprint_marker_ptr->header = msg->header;
        predicted_path_footprint_marker_ptr->id =
          uuid_to_marker_id(object.object_id) + path_count * PATH_ID_CONSTANT;
        path_count++;
        markers.push_back(predicted_path_footprint_marker_ptr);
      }
    }

    // Add confidence text marker for each candidate path
    path_count = 0;
    for (const auto & predicted_path : object.kinematics.predicted_paths) {
      if (predicted_path.path.empty()) {
        continue;
      }
      auto path_confidence_marker =
        get_path_confidence_marker_ptr(object.object_id, predicted_path);
      if (path_confidence_marker) {
        auto path_confidence_marker_ptr = path_confidence_marker.value();
        path_confidence_marker_ptr->header = msg->header;
        path_confidence_marker_ptr->id =
          uuid_to_marker_id(object.object_id) + path_count * PATH_ID_CONSTANT;
        path_count++;
        markers.push_back(path_confidence_marker_ptr);
      }
    }
  }

  return markers;
}

void PredictedObjectsDisplay::processMessage(PredictedObjects::ConstSharedPtr msg)
{
  {
    std::unique_lock<std::mutex> lock(mutex);
    this->msg = msg;
  }
  condition.notify_one();
}

#ifdef RVIZ_COMMON_CHRONO_UPDATE
void PredictedObjectsDisplay::update(
  std::chrono::nanoseconds wall_dt, std::chrono::nanoseconds ros_dt)
#else
void PredictedObjectsDisplay::update(float wall_dt, float ros_dt)
#endif
{
  std::unique_lock<std::mutex> lock(mutex);

  if (!markers.empty()) {
    std::set new_marker_ids = std::set<rviz_default_plugins::displays::MarkerID>();
    for (const auto & marker : markers) {
      rviz_default_plugins::displays::MarkerID marker_id =
        rviz_default_plugins::displays::MarkerID(marker->ns, marker->id);
      add_marker(marker);
      new_marker_ids.insert(marker_id);
    }
    for (auto itr = existing_marker_ids.begin(); itr != existing_marker_ids.end(); itr++) {
      if (new_marker_ids.find(*itr) == new_marker_ids.end()) {
        deleteMarker(*itr);
      }
    }
    existing_marker_ids = new_marker_ids;

    markers.clear();
  }

  lock.unlock();

  ObjectPolygonDisplayBase<autoware_perception_msgs::msg::PredictedObjects>::update(
    wall_dt, ros_dt);
}

}  // namespace object_detection
}  // namespace rviz_plugins
}  // namespace autoware

// Export the plugin
#include <pluginlib/class_list_macros.hpp>  // NOLINT
PLUGINLIB_EXPORT_CLASS(
  autoware::rviz_plugins::object_detection::PredictedObjectsDisplay, rviz_common::Display)
