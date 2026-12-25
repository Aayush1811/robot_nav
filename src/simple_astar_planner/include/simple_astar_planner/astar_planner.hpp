#ifndef SIMPLE_ASTAR_PLANNER__ASTAR_PLANNER_HPP_
#define SIMPLE_ASTAR_PLANNER__ASTAR_PLANNER_HPP_

#include <functional>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.hpp"

namespace simple_astar_planner
{

class AStarPlanner : public nav2_core::GlobalPlanner
{
public:
  AStarPlanner() = default;
  ~AStarPlanner() override = default;

  // 1. Called when planner_server enters on_configure: read YAML params & grab costmap
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  // 2–4. Lifecycle hooks (empty here, but required to override)
  void cleanup() override;
  void activate() override;
  void deactivate() override;

  // 5. Called on every /compute_path_to_pose request: runs A* and returns /plan
  nav_msgs::msg::Path createPlan(
    const geometry_msgs::msg::PoseStamped & start,
    const geometry_msgs::msg::PoseStamped & goal,
    std::function<bool()> cancel_checker) override;

private:
  bool isCellBlocked(unsigned char cost) const;

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("AStarPlanner")};
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  std::string name_;
  std::string global_frame_;

  // Simple tunable YAML parameters
  bool allow_unknown_{true};
  double cost_weight_{2.0};  // 0.0 = pure shortest-distance A*; >0 keeps clear of walls
};

}  // namespace simple_astar_planner

#endif  // SIMPLE_ASTAR_PLANNER__ASTAR_PLANNER_HPP_