#ifndef PB_NAV2_PLUGINS__PLANNERS__ESCAPE_THETA_STAR_PLANNER_HPP_
#define PB_NAV2_PLUGINS__PLANNERS__ESCAPE_THETA_STAR_PLANNER_HPP_

#include <string>
#include "geometry_msgs/msg/point.hpp"
#include "nav2_theta_star_planner/theta_star_planner.hpp"

namespace pb_nav2_plugins
{

class EscapeThetaStarPlanner : public nav2_theta_star_planner::ThetaStarPlanner
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;

private:
  bool tunnel_cost_cap_enabled_{false};
  int tunnel_cost_cap_{40};
  std::vector<std::vector<geometry_msgs::msg::Point>> tunnel_cost_polygons_;
  bool isPointInPolygon(
    double x, double y,
    const std::vector<geometry_msgs::msg::Point> & polygon) const;
};

}  // namespace pb_nav2_plugins

#endif  // PB_NAV2_PLUGINS__PLANNERS__ESCAPE_THETA_STAR_PLANNER_HPP_
