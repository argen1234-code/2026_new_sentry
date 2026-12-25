#include "pb_nav2_plugins/planners/escape_theta_star_planner.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace pb_nav2_plugins
{

namespace
{
constexpr double kStartEscapeRadius = 0.40;  // 与控制器 min_check_dist=0.39 对齐
constexpr unsigned char kPlannerLethal = 252;  // ThetaStar LETHAL_COST
}  // namespace

void EscapeThetaStarPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  nav2_theta_star_planner::ThetaStarPlanner::configure(parent, name, tf, costmap_ros);
  auto node = parent.lock();
  if (!node) {
    return;
  }
  tunnel_cost_cap_enabled_ =
    node->declare_parameter(name_ + ".tunnel_cost_cap_enabled", false);
  tunnel_cost_cap_ = node->declare_parameter(name_ + ".tunnel_cost_cap", 40);
  tunnel_cost_cap_ = std::max(1, std::min(251, tunnel_cost_cap_));
  tunnel_cost_polygons_.clear();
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
          logger_, "%s has <6 values; tunnel_cost polygon ignored",
          param_name.c_str());
        return;
      }
      tunnel_cost_polygons_.push_back(std::move(polygon));
    };
  add_tunnel_polygon(name_ + ".tunnel_cost_polygon");
  add_tunnel_polygon(name_ + ".tunnel_cost_polygon_2");
  if (tunnel_cost_cap_enabled_ && tunnel_cost_polygons_.empty()) {
    RCLCPP_WARN(
      logger_, "tunnel_cost_cap_enabled=true but no valid tunnel_cost_polygon; disabled");
    tunnel_cost_cap_enabled_ = false;
  }
  RCLCPP_INFO(
    logger_, "tunnel_cost_cap: enabled=%d cap=%d polygons=%zu",
    tunnel_cost_cap_enabled_ ? 1 : 0, tunnel_cost_cap_, tunnel_cost_polygons_.size());
}

bool EscapeThetaStarPlanner::isPointInPolygon(
  double x, double y,
  const std::vector<geometry_msgs::msg::Point> & polygon) const
{
  if (polygon.size() < 3) {
    return false;
  }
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
  return inside;
}

nav_msgs::msg::Path EscapeThetaStarPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  auto costmap = planner_ ? planner_->costmap_ : nullptr;
  if (!costmap) {
    return nav2_theta_star_planner::ThetaStarPlanner::createPlan(start, goal);
  }

  struct SavedCell {unsigned int mx; unsigned int my; unsigned char cost;};
  std::vector<SavedCell> saved;

  geometry_msgs::msg::PoseStamped start_costmap = start;
  const auto & global_frame = global_frame_;
  bool start_mapped = false;
  if (start.header.frame_id != global_frame) {
    try {
      const auto tf = tf_->lookupTransform(
        global_frame, start.header.frame_id, start.header.stamp,
        tf2::durationFromSec(0.1));
      tf2::doTransform(start, start_costmap, tf);
      start_mapped = true;
    } catch (const tf2::TransformException &) {
      start_mapped = false;
    }
  } else {
    start_mapped = true;
  }

  unsigned int smx = 0, smy = 0;
  if (start_mapped &&
      !costmap->worldToMap(
        start_costmap.pose.position.x, start_costmap.pose.position.y, smx, smy))
  {
    start_mapped = false;
  }

  if (start_mapped) {
    const unsigned char start_cost = costmap->getCost(smx, smy);
    if (start_cost >= kPlannerLethal) {
      // 起点格被 lethal/inscribed 膨胀覆盖：临时清掉起点附近 footprint 半径内的
      // 致命格，让 ThetaStar 能规划出离开起点的路径；规划完成后恢复原代价。
      const double cx = start_costmap.pose.position.x;
      const double cy = start_costmap.pose.position.y;
      const double res = costmap->getResolution();
      const double r_cells = std::ceil(kStartEscapeRadius / res) + 1.0;
      const int mx0 = std::max(0, static_cast<int>(smx - r_cells));
      const int mx1 = std::min(static_cast<int>(costmap->getSizeInCellsX()) - 1,
        static_cast<int>(smx + r_cells));
      const int my0 = std::max(0, static_cast<int>(smy - r_cells));
      const int my1 = std::min(static_cast<int>(costmap->getSizeInCellsY()) - 1,
        static_cast<int>(smy + r_cells));
      for (int my = my0; my <= my1; ++my) {
        for (int mx = mx0; mx <= mx1; ++mx) {
          double wx = 0.0, wy = 0.0;
          costmap->mapToWorld(static_cast<unsigned int>(mx), static_cast<unsigned int>(my), wx, wy);
          if (std::hypot(wx - cx, wy - cy) > kStartEscapeRadius) {
            continue;
          }
          const unsigned char c = costmap->getCost(static_cast<unsigned int>(mx),
            static_cast<unsigned int>(my));
          if (c >= kPlannerLethal) {
            saved.push_back({static_cast<unsigned int>(mx), static_cast<unsigned int>(my), c});
            costmap->setCost(static_cast<unsigned int>(mx), static_cast<unsigned int>(my),
              nav2_costmap_2d::FREE_SPACE);
          }
        }
      }
      RCLCPP_WARN_THROTTLE(
        logger_, *(clock_), 1000,
        "Start pose is in lethal/inscribed cost=%u; temporarily clearing cells "
        "within %.2fm for planning escape.",
        static_cast<unsigned int>(start_cost), kStartEscapeRadius);
    }
  }

  if (tunnel_cost_cap_enabled_ && !tunnel_cost_polygons_.empty() &&
      (global_frame_ == "map" || global_frame_.empty()))
  {
    const unsigned char cap = static_cast<unsigned char>(tunnel_cost_cap_);
    const double res = costmap->getResolution();
    const int size_x = static_cast<int>(costmap->getSizeInCellsX());
    const int size_y = static_cast<int>(costmap->getSizeInCellsY());
    size_t capped_cells = 0;
    for (const auto & polygon : tunnel_cost_polygons_) {
      double xmin = polygon[0].x, xmax = polygon[0].x;
      double ymin = polygon[0].y, ymax = polygon[0].y;
      for (const auto & p : polygon) {
        xmin = std::min(xmin, p.x);
        xmax = std::max(xmax, p.x);
        ymin = std::min(ymin, p.y);
        ymax = std::max(ymax, p.y);
      }
      const int mx0 = std::max(0, static_cast<int>(
          std::floor((xmin - costmap->getOriginX()) / res)));
      const int mx1 = std::min(size_x - 1, static_cast<int>(
          std::ceil((xmax - costmap->getOriginX()) / res)));
      const int my0 = std::max(0, static_cast<int>(
          std::floor((ymin - costmap->getOriginY()) / res)));
      const int my1 = std::min(size_y - 1, static_cast<int>(
          std::ceil((ymax - costmap->getOriginY()) / res)));
      for (int my = my0; my <= my1; ++my) {
        for (int mx = mx0; mx <= mx1; ++mx) {
          double wx = 0.0, wy = 0.0;
          costmap->mapToWorld(
            static_cast<unsigned int>(mx), static_cast<unsigned int>(my), wx, wy);
          if (!isPointInPolygon(wx, wy, polygon)) {
            continue;
          }
          const unsigned int idx_mx = static_cast<unsigned int>(mx);
          const unsigned int idx_my = static_cast<unsigned int>(my);
          const unsigned char c = costmap->getCost(idx_mx, idx_my);
          if (c > cap && c < kPlannerLethal) {
            saved.push_back({idx_mx, idx_my, c});
            costmap->setCost(idx_mx, idx_my, cap);
            ++capped_cells;
          }
        }
      }
    }
    if (capped_cells > 0) {
      RCLCPP_DEBUG(
        logger_, "tunnel_cost_cap: %zu cells capped to %u", capped_cells,
        static_cast<unsigned int>(cap));
    }
  }

  auto path = nav2_theta_star_planner::ThetaStarPlanner::createPlan(start, goal);

  for (auto it = saved.rbegin(); it != saved.rend(); ++it) {
    costmap->setCost(it->mx, it->my, it->cost);
  }
  return path;
}

}  // namespace pb_nav2_plugins

PLUGINLIB_EXPORT_CLASS(pb_nav2_plugins::EscapeThetaStarPlanner, nav2_core::GlobalPlanner)
