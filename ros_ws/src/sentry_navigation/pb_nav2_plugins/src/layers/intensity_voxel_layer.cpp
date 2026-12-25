// Copyright 2025 Lihan Chen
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

#include "pb_nav2_plugins/layers/intensity_voxel_layer.hpp"

#include <vector>

#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#define VOXEL_BITS 16

using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;

using nav2_costmap_2d::Observation;
using nav2_costmap_2d::ObservationBuffer;

namespace pb_nav2_costmap_2d
{

void IntensityVoxelLayer::onInitialize()
{
  auto node = node_.lock();
  clock_ = node->get_clock();
  ObstacleLayer::onInitialize();
  footprint_clearing_enabled_ =
    node->get_parameter(name_ + ".footprint_clearing_enabled").as_bool();
  enabled_ = node->get_parameter(name_ + ".enabled").as_bool();
  max_obstacle_height_ = node->get_parameter(name_ + ".max_obstacle_height").as_double();
  // Humble 中 combination_method_ 是 int；Jazzy 才引入 CombinationMethod 枚举。
  combination_method_ = static_cast<int>(
    node->get_parameter(name_ + ".combination_method").as_int());

  size_z_ = node->declare_parameter(name_ + ".z_voxels", 16);
  origin_z_ = node->declare_parameter(name_ + ".origin_z", 16.0);
  min_obstacle_intensity_ = node->declare_parameter(name_ + ".min_obstacle_intensity", 0.1);
  max_obstacle_intensity_ = node->declare_parameter(name_ + ".max_obstacle_intensity", 2.0);
  z_resolution_ = node->declare_parameter(name_ + ".z_resolution", 0.05);
  unknown_threshold_ =
    node->declare_parameter(name_ + ".unknown_threshold", 15) + (VOXEL_BITS - size_z_);
  
  // Footprint-based filtering parameters
  use_footprint_filter_ = node->declare_parameter(name_ + ".use_footprint_filter", false);
  footprint_padding_ = node->declare_parameter(name_ + ".footprint_padding", 0.0);
  
  // Initialize padded footprint
  if (use_footprint_filter_) {
    auto footprint = getFootprint();
    for (const auto& point : footprint) {
      geometry_msgs::msg::Point p;
      // Add padding to footprint (expand outward)
      double angle = std::atan2(point.y, point.x);
      double dist = std::sqrt(point.x * point.x + point.y * point.y);
      p.x = (dist + footprint_padding_) * std::cos(angle);
      p.y = (dist + footprint_padding_) * std::sin(angle);
      p.z = 0.0;
      padded_footprint_.push_back(p);
    }
  }
  mark_threshold_ = node->declare_parameter(name_ + ".mark_threshold", 0);
  publish_voxel_ = node->declare_parameter(name_ + ".publish_voxel_map", false);
  centerline_attract_enabled_ =
    node->declare_parameter(name_ + ".centerline_attract_enabled", false);
  cl_x1_ = node->declare_parameter(name_ + ".centerline_x1", 0.0);
  cl_y1_ = node->declare_parameter(name_ + ".centerline_y1", 0.0);
  cl_x2_ = node->declare_parameter(name_ + ".centerline_x2", 0.0);
  cl_y2_ = node->declare_parameter(name_ + ".centerline_y2", 0.0);
  cl_half_width_ = node->declare_parameter(name_ + ".centerline_half_width", 0.65);
  cl_max_cost_ = node->declare_parameter(name_ + ".centerline_max_cost", 220.0);

  tunnel_filter_enabled_ = node->declare_parameter(name_ + ".tunnel_filter_enabled", false);
  tunnel_filter_margin_ = node->declare_parameter(name_ + ".tunnel_filter_margin", 0.0);
  tunnel_filter_polygons_map_.clear();
  auto add_tunnel_polygon = [&](const std::string & param_name) {
      const auto flat = node->declare_parameter(param_name, std::vector<double>{});
      if (flat.empty()) {
        return;
      }
      std::vector<geometry_msgs::msg::Point> polygon;
      for (size_t i = 0; i + 1 < flat.size(); i += 2) {
        geometry_msgs::msg::Point p;
        p.x = flat[i];
        p.y = flat[i + 1];
        p.z = 0.0;
        polygon.push_back(p);
      }
      if (polygon.size() < 3) {
        RCLCPP_WARN(
          logger_, "%s: %s has <6 values; polygon ignored",
          name_.c_str(), param_name.c_str());
        return;
      }
      tunnel_filter_polygons_map_.push_back(std::move(polygon));
    };
  add_tunnel_polygon(name_ + ".tunnel_filter_polygon");
  add_tunnel_polygon(name_ + ".tunnel_filter_polygon_2");
  if (tunnel_filter_enabled_ && tunnel_filter_polygons_map_.empty()) {
    RCLCPP_WARN(
      logger_, "%s: tunnel_filter_enabled=true but no valid tunnel_filter_polygon; disabled",
      name_.c_str());
    tunnel_filter_enabled_ = false;
  }
  if (tunnel_filter_enabled_) {
    RCLCPP_INFO(
      logger_, "%s: tunnel_filter enabled: %zu polygon(s)",
      name_.c_str(), tunnel_filter_polygons_map_.size());
  }

  if (publish_voxel_) {
    voxel_pub_ = node->create_publisher<nav2_msgs::msg::VoxelGrid>("voxel_grid", 1);
  }

  matchSize();
}

IntensityVoxelLayer::~IntensityVoxelLayer() {}

void IntensityVoxelLayer::updateFootprint(
  double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y, double * max_x,
  double * max_y)
{
  if (!footprint_clearing_enabled_) {
    return;
  }

  nav2_costmap_2d::transformFootprint(
    robot_x, robot_y, robot_yaw, getFootprint(), transformed_footprint_);

  for (auto & i : transformed_footprint_) {
    touch(i.x, i.y, min_x, min_y, max_x, max_y);
  }

  setConvexPolygonCost(transformed_footprint_, nav2_costmap_2d::FREE_SPACE);
}

void IntensityVoxelLayer::matchSize()
{
  ObstacleLayer::matchSize();
  voxel_grid_.resize(size_x_, size_y_, size_z_);
}

void IntensityVoxelLayer::reset()
{
  ObstacleLayer::reset();
  resetMaps();
}

void IntensityVoxelLayer::resetMaps()
{
  ObstacleLayer::resetMaps();
  voxel_grid_.reset();
}

void IntensityVoxelLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw, double * min_x, double * min_y, double * max_x,
  double * max_y)
{
  // update origin information for rolling costmap publication
  if (rolling_window_) {
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
  }

  // reset maps each iteration
  resetMaps();

  // if not enabled, stop here
  if (!enabled_) {
    return;
  }

  // get the maximum sized window required to operate
  useExtraBounds(min_x, min_y, max_x, max_y);

  // get the marking observations
  bool current = true;
  std::vector<Observation> observations, clearing_observations;
  current = getMarkingObservations(observations) && current;
  current = getClearingObservations(clearing_observations) && current;

  // update the global current status
  current_ = current;

  // raytrace freespace: clear costmap cells along the line of sight from sensor origin to each
  // point, so that when a dynamic obstacle moves away the stale cells are cleared.
  // This delegates to ObstacleLayer::raytraceFreespace which handles the 2-D Bresenham logic.
  for (const auto & obs : clearing_observations) {
    raytraceFreespace(obs, min_x, min_y, max_x, max_y);
  }

  tunnel_filter_polygons_global_.clear();
  if (tunnel_filter_enabled_) {
    tunnel_filter_polygons_global_ = transformTunnelPolygonsToGlobal();
  }

  // place the new obstacles into a priority queue... each with a priority of zero to begin with
  for (const auto & obs : observations) {
    double sq_obstacle_max_range = obs.obstacle_max_range_ * obs.obstacle_max_range_;
    double sq_obstacle_min_range = obs.obstacle_min_range_ * obs.obstacle_min_range_;

    sensor_msgs::PointCloud2ConstIterator<float> it_x(*obs.cloud_, "x");
    sensor_msgs::PointCloud2ConstIterator<float> it_y(*obs.cloud_, "y");
    sensor_msgs::PointCloud2ConstIterator<float> it_z(*obs.cloud_, "z");
    sensor_msgs::PointCloud2ConstIterator<float> it_i(*obs.cloud_, "intensity");
    for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++it_i) {
      double px = *it_x, py = *it_y, pz = *it_z;

      // if the obstacle is too low/high, we won't add it
      if (pz < min_obstacle_height_ || pz > max_obstacle_height_) {
        continue;
      }

      // if the intensity is not in the range we want, we won't add it
      if (*it_i < min_obstacle_intensity_ || *it_i > max_obstacle_intensity_) {
        continue;
      }

      if (!tunnel_filter_polygons_global_.empty() &&
          isInAnyTunnelFilterRegion(px, py))
      {
        continue;
      }

      // compute the squared distance from the hitpoint to the pointcloud's origin
      double sq_dist = (px - obs.origin_.x) * (px - obs.origin_.x) +
                       (py - obs.origin_.y) * (py - obs.origin_.y) +
                       (pz - obs.origin_.z) * (pz - obs.origin_.z);

      // if the point is far/close enough away... we won't consider it
      if (sq_dist <= sq_obstacle_min_range || sq_dist >= sq_obstacle_max_range) {
        continue;
      }
      
      // Footprint-based filtering: check if point is inside robot footprint
      if (use_footprint_filter_ && !padded_footprint_.empty()) {
        double rel_x = px - robot_x;
        double rel_y = py - robot_y;
        
        // Rotate point to robot's local frame
        double cos_yaw = std::cos(-robot_yaw);
        double sin_yaw = std::sin(-robot_yaw);
        double local_x = rel_x * cos_yaw - rel_y * sin_yaw;
        double local_y = rel_x * sin_yaw + rel_y * cos_yaw;
        
        if (isPointInPolygon(local_x, local_y, padded_footprint_)) {
          continue;  // Skip points inside robot footprint
        }
      }

      // now we need to compute the map coordinates for the observation
      unsigned int mx, my, mz;
      if (pz < origin_z_) {
        if (!worldToMap3D(px, py, origin_z_, mx, my, mz)) {
          continue;
        }
      } else if (!worldToMap3D(px, py, pz, mx, my, mz)) {
        continue;
      }

      // mark the cell in the voxel grid and check if we should also mark it in the costmap
      if (voxel_grid_.markVoxelInMap(mx, my, mz, mark_threshold_)) {
        unsigned int index = getIndex(mx, my);

        costmap_[index] = LETHAL_OBSTACLE;
        touch(static_cast<double>(px), static_cast<double>(py), min_x, min_y, max_x, max_y);
      }
    }
  }

  if (publish_voxel_) {
    nav2_msgs::msg::VoxelGrid grid_msg;
    unsigned int size = voxel_grid_.sizeX() * voxel_grid_.sizeY();
    grid_msg.size_x = voxel_grid_.sizeX();
    grid_msg.size_y = voxel_grid_.sizeY();
    grid_msg.size_z = voxel_grid_.sizeZ();
    grid_msg.data.resize(size);
    memcpy(&grid_msg.data[0], voxel_grid_.getData(), size * sizeof(unsigned int));

    grid_msg.origin.x = origin_x_;
    grid_msg.origin.y = origin_y_;
    grid_msg.origin.z = origin_z_;

    grid_msg.resolutions.x = resolution_;
    grid_msg.resolutions.y = resolution_;
    grid_msg.resolutions.z = z_resolution_;
    grid_msg.header.frame_id = global_frame_;
    grid_msg.header.stamp = clock_->now();
    voxel_pub_->publish(grid_msg);
  }

  updateFootprint(robot_x, robot_y, robot_yaw, min_x, min_y, max_x, max_y);
  applyCenterlineAttraction(min_x, min_y, max_x, max_y);
}

void IntensityVoxelLayer::applyCenterlineAttraction(
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!centerline_attract_enabled_ || cl_half_width_ <= 0.0) {
    return;
  }
  const double vx = cl_x2_ - cl_x1_;
  const double vy = cl_y2_ - cl_y1_;
  const double len2 = vx * vx + vy * vy;
  if (len2 < 1e-9) {
    return;
  }
  const double xmin = std::min(cl_x1_, cl_x2_) - cl_half_width_;
  const double xmax = std::max(cl_x1_, cl_x2_) + cl_half_width_;
  const double ymin = std::min(cl_y1_, cl_y2_) - cl_half_width_;
  const double ymax = std::max(cl_y1_, cl_y2_) + cl_half_width_;
  const int mx0 = std::max(0, static_cast<int>((xmin - origin_x_) / resolution_));
  const int mx1 = std::min(static_cast<int>(size_x_) - 1,
    static_cast<int>((xmax - origin_x_) / resolution_));
  const int my0 = std::max(0, static_cast<int>((ymin - origin_y_) / resolution_));
  const int my1 = std::min(static_cast<int>(size_y_) - 1,
    static_cast<int>((ymax - origin_y_) / resolution_));
  for (int my = my0; my <= my1; ++my) {
    for (int mx = mx0; mx <= mx1; ++mx) {
      double wx = 0.0, wy = 0.0;
      mapToWorld(static_cast<unsigned int>(mx), static_cast<unsigned int>(my), wx, wy);
      double t = ((wx - cl_x1_) * vx + (wy - cl_y1_) * vy) / len2;
      if (t < 0.0 || t > 1.0) {
        continue;
      }
      const double px = cl_x1_ + t * vx;
      const double py = cl_y1_ + t * vy;
      const double d = std::hypot(wx - px, wy - py);
      if (d >= cl_half_width_) {
        continue;
      }
      const double ratio = d / cl_half_width_;
      const double raw = std::min(250.0, cl_max_cost_ * ratio);
      if (raw <= 0.5) {
        continue;
      }
      const unsigned char penalty = static_cast<unsigned char>(raw);
      const unsigned int idx = getIndex(static_cast<unsigned int>(mx), static_cast<unsigned int>(my));
      if (penalty > costmap_[idx]) {
        costmap_[idx] = penalty;
        touch(wx, wy, min_x, min_y, max_x, max_y);
      }
    }
  }
}

void IntensityVoxelLayer::updateOrigin(double new_origin_x, double new_origin_y)
{
  // project the new origin into the grid
  int cell_ox, cell_oy;
  cell_ox = static_cast<int>((new_origin_x - origin_x_) / resolution_);
  cell_oy = static_cast<int>((new_origin_y - origin_y_) / resolution_);

  // update the origin with the appropriate world coordinates
  origin_x_ = origin_x_ + cell_ox * resolution_;
  origin_y_ = origin_y_ + cell_oy * resolution_;
}

std::vector<std::vector<geometry_msgs::msg::Point>>
IntensityVoxelLayer::transformTunnelPolygonsToGlobal() const
{
  std::vector<std::vector<geometry_msgs::msg::Point>> out;
  if (global_frame_ == "map" || global_frame_.empty()) {
    return tunnel_filter_polygons_map_;
  }
  if (tf_ == nullptr) {
    return out;
  }
  try {
    const auto tf_stamped = tf_->lookupTransform(
      global_frame_, "map", tf2::TimePointZero, tf2::durationFromSec(0.05));
    out.reserve(tunnel_filter_polygons_map_.size());
    for (const auto & polygon_map : tunnel_filter_polygons_map_) {
      std::vector<geometry_msgs::msg::Point> polygon_global;
      polygon_global.reserve(polygon_map.size());
      for (const auto & p_map : polygon_map) {
        geometry_msgs::msg::PointStamped in, transformed;
        in.header.frame_id = "map";
        in.header.stamp = tf_stamped.header.stamp;
        in.point = p_map;
        tf2::doTransform(in, transformed, tf_stamped);
        polygon_global.push_back(transformed.point);
      }
      out.push_back(std::move(polygon_global));
    }
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000, "%s: tunnel filter TF %s<-map failed: %s",
      name_.c_str(), global_frame_.c_str(), ex.what());
    out.clear();
  }
  return out;
}

bool IntensityVoxelLayer::isInAnyTunnelFilterRegion(double x, double y) const
{
  for (const auto & polygon : tunnel_filter_polygons_global_) {
    if (isInTunnelFilterRegion(x, y, polygon)) {
      return true;
    }
  }
  return false;
}

bool IntensityVoxelLayer::isInTunnelFilterRegion(
  double x, double y, const std::vector<geometry_msgs::msg::Point>& polygon) const
{
  if (polygon.size() < 3) {
    return false;
  }
  // point inside polygon test
  bool inside = false;
  const size_t n = polygon.size();
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const double xi = polygon[i].x, yi = polygon[i].y;
    const double xj = polygon[j].x, yj = polygon[j].y;
    const bool intersect =
      ((yi > y) != (yj > y)) &&
      (x < (xj - xi) * (y - yi) / ((yj - yi) + 1e-12) + xi);
    if (intersect) {
      inside = !inside;
    }
  }
  if (inside) {
    return true;
  }
  if (tunnel_filter_margin_ <= 0.0) {
    return false;
  }
  // distance to polygon boundary edges <= margin
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const double ax = polygon[j].x, ay = polygon[j].y;
    const double bx = polygon[i].x, by = polygon[i].y;
    const double abx = bx - ax, aby = by - ay;
    const double denom = abx * abx + aby * aby;
    double t = 0.0;
    if (denom > 1e-12) {
      t = ((x - ax) * abx + (y - ay) * aby) / denom;
      t = std::max(0.0, std::min(1.0, t));
    }
    const double px = ax + t * abx;
    const double py = ay + t * aby;
    if (std::hypot(x - px, y - py) <= tunnel_filter_margin_) {
      return true;
    }
  }
  return false;
}

// Ray casting algorithm to check if a point is inside a polygon
bool IntensityVoxelLayer::isPointInPolygon(
  double x, double y, const std::vector<geometry_msgs::msg::Point>& polygon)
{
  if (polygon.size() < 3) {
    return false;
  }
  
  bool inside = false;
  size_t j = polygon.size() - 1;
  
  for (size_t i = 0; i < polygon.size(); i++) {
    if (((polygon[i].y > y) != (polygon[j].y > y)) &&
        (x < (polygon[j].x - polygon[i].x) * (y - polygon[i].y) /
             (polygon[j].y - polygon[i].y) + polygon[i].x))
    {
      inside = !inside;
    }
    j = i;
  }
  
  return inside;
}

}  // namespace pb_nav2_costmap_2d

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(pb_nav2_costmap_2d::IntensityVoxelLayer, nav2_costmap_2d::Layer)
