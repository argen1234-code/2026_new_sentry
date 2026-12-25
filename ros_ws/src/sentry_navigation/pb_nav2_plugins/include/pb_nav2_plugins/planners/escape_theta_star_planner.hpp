#ifndef PB_NAV2_PLUGINS__PLANNERS__ESCAPE_THETA_STAR_PLANNER_HPP_
#define PB_NAV2_PLUGINS__PLANNERS__ESCAPE_THETA_STAR_PLANNER_HPP_

#include <string>
#include "nav2_theta_star_planner/theta_star_planner.hpp"

namespace pb_nav2_plugins
{

class EscapeThetaStarPlanner : public nav2_theta_star_planner::ThetaStarPlanner
{
public:
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal) override;
};

}  // namespace pb_nav2_plugins

#endif  // PB_NAV2_PLUGINS__PLANNERS__ESCAPE_THETA_STAR_PLANNER_HPP_
