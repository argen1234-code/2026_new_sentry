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

nav_msgs::msg::Path EscapeThetaStarPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal)
{
  auto costmap = planner_ ? planner_->costmap_ : nullptr;
  if (!costmap) {
    return nav2_theta_star_planner::ThetaStarPlanner::createPlan(start, goal);
  }

  geometry_msgs::msg::PoseStamped start_costmap = start;
  const auto & global_frame = global_frame_;
  if (start.header.frame_id != global_frame) {
    try {
      const auto tf = tf_->lookupTransform(
        global_frame, start.header.frame_id, start.header.stamp,
        tf2::durationFromSec(0.1));
      tf2::doTransform(start, start_costmap, tf);
    } catch (const tf2::TransformException &) {
      return nav2_theta_star_planner::ThetaStarPlanner::createPlan(start, goal);
    }
  }

  unsigned int smx = 0, smy = 0;
  if (!costmap->worldToMap(
      start_costmap.pose.position.x, start_costmap.pose.position.y, smx, smy))
  {
    return nav2_theta_star_planner::ThetaStarPlanner::createPlan(start, goal);
  }

  const unsigned char start_cost = costmap->getCost(smx, smy);
  if (start_cost < kPlannerLethal) {
    return nav2_theta_star_planner::ThetaStarPlanner::createPlan(start, goal);
  }

  // 起点格被 lethal/inscribed 膨胀覆盖：临时清掉起点附近 footprint 半径内的
  // 致命格，让 ThetaStar 能规划出离开起点的路径；规划完成后恢复原代价。
  struct SavedCell {unsigned int mx; unsigned int my; unsigned char cost;};
  std::vector<SavedCell> saved;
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
    "Start pose is in lethal/inscribed cost=%u; temporarily clearing %zu cells "
    "within %.2fm for planning escape.",
    static_cast<unsigned int>(start_cost), saved.size(), kStartEscapeRadius);

  auto path = nav2_theta_star_planner::ThetaStarPlanner::createPlan(start, goal);

  for (const auto & cell : saved) {
    costmap->setCost(cell.mx, cell.my, cell.cost);
  }
  return path;
}

}  // namespace pb_nav2_plugins

PLUGINLIB_EXPORT_CLASS(pb_nav2_plugins::EscapeThetaStarPlanner, nav2_core::GlobalPlanner)
