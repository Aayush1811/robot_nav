#include "simple_astar_planner/astar_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <queue>
#include <vector>

#include "nav2_core/planner_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace simple_astar_planner
{

namespace
{
struct AStarNode
{
  unsigned int x;
  unsigned int y;
  double f;  // f = g + h (total estimated cost)
};

struct CompareAStarNode
{
  bool operator()(const AStarNode & a, const AStarNode & b) const
  {
    return a.f > b.f;  // priority_queue is a max-heap by default; invert for min-heap
  }
};
}  // namespace

void AStarPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> /*tf*/,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent;
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("Failed to lock lifecycle node in AStarPlanner::configure");
  }

  name_ = name;
  logger_ = node->get_logger();
  costmap_ = costmap_ros->getCostmap();
  global_frame_ = costmap_ros->getGlobalFrameID();

  // Declare custom YAML parameters under planner_server -> GridBased
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".allow_unknown", rclcpp::ParameterValue(true));
  nav2_util::declare_parameter_if_not_declared(
    node, name_ + ".cost_weight", rclcpp::ParameterValue(2.0));

  node->get_parameter(name_ + ".allow_unknown", allow_unknown_);
  node->get_parameter(name_ + ".cost_weight", cost_weight_);

  RCLCPP_INFO(
    logger_, "Configured simple A* planner '%s' (allow_unknown=%s, cost_weight=%.2f)",
    name_.c_str(), allow_unknown_ ? "true" : "false", cost_weight_);
}

void AStarPlanner::cleanup()
{
  RCLCPP_INFO(logger_, "Cleaning up plugin %s", name_.c_str());
}

void AStarPlanner::activate()
{
  RCLCPP_INFO(logger_, "Activating plugin %s", name_.c_str());
}

void AStarPlanner::deactivate()
{
  RCLCPP_INFO(logger_, "Deactivating plugin %s", name_.c_str());
}

bool AStarPlanner::isCellBlocked(unsigned char cost) const
{
  if (cost == nav2_costmap_2d::NO_INFORMATION) {  // 255
    return !allow_unknown_;
  }
  // 253 (inscribed) and 254 (lethal obstacle) cannot be occupied by robot center
  return cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
}

nav_msgs::msg::Path AStarPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  nav_msgs::msg::Path global_path;
  auto node = node_.lock();
  if (!node) {
    throw nav2_core::PlannerException("Failed to lock lifecycle node in createPlan");
  }

  // Ensure start and goal are in the global costmap frame (typically "map")
  if (start.header.frame_id != global_frame_ || goal.header.frame_id != global_frame_) {
    RCLCPP_ERROR(
      logger_, "Start/goal frame must be '%s' (got '%s' and '%s')",
      global_frame_.c_str(), start.header.frame_id.c_str(), goal.header.frame_id.c_str());
    return global_path;
  }

  global_path.header.stamp = node->now();
  global_path.header.frame_id = global_frame_;

  // Lock the costmap while reading cells so live updates don't race with A*
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));

  // 1. Convert world coordinates (meters) -> grid indices (cells)
  unsigned int start_mx = 0, start_my = 0;
  unsigned int goal_mx = 0, goal_my = 0;

  if (!costmap_->worldToMap(start.pose.position.x, start.pose.position.y, start_mx, start_my)) {
    throw nav2_core::StartOutsideMapBounds("Start pose is outside the global costmap");
  }
  if (!costmap_->worldToMap(goal.pose.position.x, goal.pose.position.y, goal_mx, goal_my)) {
    throw nav2_core::GoalOutsideMapBounds("Goal pose is outside the global costmap");
  }

  if (isCellBlocked(costmap_->getCost(start_mx, start_my))) {
    throw nav2_core::StartOccupied("Start cell is occupied");
  }
  if (isCellBlocked(costmap_->getCost(goal_mx, goal_my))) {
    throw nav2_core::GoalOccupied("Goal cell is occupied");
  }

  // Edge case: start and goal fall in the same grid cell
  if (start_mx == goal_mx && start_my == goal_my) {
    global_path.poses.push_back(goal);
    return global_path;
  }

  const unsigned int width = costmap_->getSizeInCellsX();
  const unsigned int height = costmap_->getSizeInCellsY();
  const size_t total_cells = static_cast<size_t>(width) * height;

  auto toIndex = [width](unsigned int x, unsigned int y) -> size_t {
      return static_cast<size_t>(y) * width + x;
    };

  const size_t start_idx = toIndex(start_mx, start_my);
  const size_t goal_idx = toIndex(goal_mx, goal_my);

  // 2. Initialize A* data structures
  std::priority_queue<AStarNode, std::vector<AStarNode>, CompareAStarNode> open_list;
  std::vector<double> g_score(total_cells, std::numeric_limits<double>::infinity());
  std::vector<int> came_from(total_cells, -1);
  std::vector<bool> closed(total_cells, false);

  auto heuristic = [goal_mx, goal_my](unsigned int x, unsigned int y) -> double {
      return std::hypot(
        static_cast<double>(static_cast<int>(goal_mx) - static_cast<int>(x)),
        static_cast<double>(static_cast<int>(goal_my) - static_cast<int>(y)));
    };

  g_score[start_idx] = 0.0;
  open_list.push({start_mx, start_my, heuristic(start_mx, start_my)});

  // 8-connected neighbor offsets: right, left, up, down, + 4 diagonals
  const int dx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
  const int dy[8] = {0, 0, 1, -1, 1, -1, 1, -1};

  bool found = false;

  // 3. Main A* search loop
  while (!open_list.empty()) {
    // Allow Nav2 to cancel mid-search if a new goal arrives
    if (cancel_checker && cancel_checker()) {
      RCLCPP_WARN(logger_, "A* planning canceled by Nav2.");
      return global_path;
    }

    const AStarNode current = open_list.top();
    open_list.pop();
    const size_t current_idx = toIndex(current.x, current.y);

    if (closed[current_idx]) {
      continue;  // skip stale duplicate pushed earlier with a worse cost
    }
    closed[current_idx] = true;

    if (current_idx == goal_idx) {
      found = true;
      break;
    }

    for (int i = 0; i < 8; ++i) {
      const int nx = static_cast<int>(current.x) + dx[i];
      const int ny = static_cast<int>(current.y) + dy[i];

      if (nx < 0 || ny < 0 ||
        nx >= static_cast<int>(width) || ny >= static_cast<int>(height))
      {
        continue;
      }

      const unsigned int unx = static_cast<unsigned int>(nx);
      const unsigned int uny = static_cast<unsigned int>(ny);
      const size_t neighbor_idx = toIndex(unx, uny);

      if (closed[neighbor_idx]) {
        continue;
      }

      const unsigned char cell_cost = costmap_->getCost(unx, uny);
      if (isCellBlocked(cell_cost)) {
        continue;
      }

      // Move cost: 1.0 straight, sqrt(2) diagonal
      const bool is_diagonal = (dx[i] != 0 && dy[i] != 0);
      const double step_dist = is_diagonal ? std::sqrt(2.0) : 1.0;

      // Optional gentle penalty (0.0 to cost_weight_) to nudge away from inflated walls
      double inflation_penalty = 0.0;
      if (cell_cost != nav2_costmap_2d::NO_INFORMATION && cost_weight_ > 0.0) {
        inflation_penalty = cost_weight_ * (static_cast<double>(cell_cost) / 252.0);
      }

      const double tentative_g = g_score[current_idx] + step_dist + inflation_penalty;

      if (tentative_g < g_score[neighbor_idx]) {
        came_from[neighbor_idx] = static_cast<int>(current_idx);
        g_score[neighbor_idx] = tentative_g;
        const double f = tentative_g + heuristic(unx, uny);
        open_list.push({unx, uny, f});
      }
    }
  }

  if (!found) {
    throw nav2_core::NoValidPathCouldBeFound("Simple A* could not find a path to the goal");
  }

  // 4. Reconstruct path by walking came_from[] backward from goal to start
  std::vector<size_t> cell_path;
  size_t trace = goal_idx;
  while (trace != start_idx) {
    cell_path.push_back(trace);
    trace = static_cast<size_t>(came_from[trace]);
  }
  cell_path.push_back(start_idx);
  std::reverse(cell_path.begin(), cell_path.end());

  // 5. Convert grid cells -> world poses in nav_msgs::msg::Path
  global_path.poses.reserve(cell_path.size());
  for (size_t idx : cell_path) {
    const unsigned int mx = static_cast<unsigned int>(idx % width);
    const unsigned int my = static_cast<unsigned int>(idx / width);
    double wx = 0.0, wy = 0.0;
    costmap_->mapToWorld(mx, my, wx, wy);

    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = global_path.header.stamp;
    pose.header.frame_id = global_frame_;
    pose.pose.position.x = wx;
    pose.pose.position.y = wy;
    pose.pose.position.z = 0.0;
    pose.pose.orientation.w = 1.0;
    global_path.poses.push_back(pose);
  }

  // Preserve exact goal position and requested heading at the end
  global_path.poses.back().pose = goal.pose;

  RCLCPP_INFO(logger_, "Simple A* generated path with %zu poses.", global_path.poses.size());
  return global_path;
}

}  // namespace simple_astar_planner

// Register this class as a Nav2 GlobalPlanner plugin
PLUGINLIB_EXPORT_CLASS(simple_astar_planner::AStarPlanner, nav2_core::GlobalPlanner)