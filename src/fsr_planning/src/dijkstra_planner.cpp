#include "fsr_planning/dijkstra_planner.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"


#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <mutex>
#include <queue>
#include <stdexcept>
#include <utility>
#include <vector>

namespace fsr_planning
{
namespace
{
// Nav2's internal cost scale: 0 = free, 1..252 = inflated, 253 = inscribed,
// 254 = lethal, 255 = unknown. Cells at or above the inscribed value are blocked.
// Use nav2_costmap_2d::LETHAL_OBSTACLE instead to allow driving through inscribed cells.
constexpr int kBlockedCost = nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;

// Step cost is 1 + cell_value / kCostWeightDivisor. A larger divisor makes the planner
// care less about inflation. It must stay >= 1 so every step costs at least 1.
constexpr int kCostWeightDivisor = 10;
}  // namespace

void DijkstraPlanner::configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
    node_ = parent.lock();
    if (!node_)
        throw std::runtime_error("DijkstraPlanner: unable to lock parent lifecycle node");

    name_ = name;
    tf_ = tf;
    costmap_ = costmap_ros->getCostmap();
    global_frame_ = costmap_ros->getGlobalFrameID();

    smooth_client_ = rclcpp_action::create_client<nav2_msgs::action::SmoothPath>(node_, "smooth_path");
    if (!smooth_client_->wait_for_action_server(std::chrono::seconds(3))) {
        RCLCPP_ERROR(node_->get_logger(), "Action server not available after waiting");
    }
}

void DijkstraPlanner::cleanup()
{
    RCLCPP_INFO(node_->get_logger(), "Cleaning up plugin %s of type DijkstraPlanner", name_.c_str());
    costmap_ = nullptr;
    tf_.reset();
}

void DijkstraPlanner::activate()
{
    RCLCPP_INFO(node_->get_logger(), "Activating plugin %s of type DijkstraPlanner", name_.c_str());
}

void DijkstraPlanner::deactivate()
{
    RCLCPP_INFO(node_->get_logger(), "Deactivating plugin %s of type DijkstraPlanner", name_.c_str());
}

#ifdef ROS_DISTRO_HUMBLE
nav_msgs::msg::Path DijkstraPlanner::createPlan(
    const geometry_msgs::msg::PoseStamped &start,
    const geometry_msgs::msg::PoseStamped &goal)
{
    return createPlanInternal(start, goal, []() { return false; });
}
#else
nav_msgs::msg::Path DijkstraPlanner::createPlan(
    const geometry_msgs::msg::PoseStamped &start,
    const geometry_msgs::msg::PoseStamped &goal,
    std::function<bool()> cancel_checker)
{
    return createPlanInternal(start, goal, cancel_checker);
}
#endif

nav_msgs::msg::Path DijkstraPlanner::createPlanInternal(
    const geometry_msgs::msg::PoseStamped &start,
    const geometry_msgs::msg::PoseStamped &goal,
    const std::function<bool()> &cancel_checker)
{
    nav_msgs::msg::Path empty_path;
    empty_path.header.frame_id = global_frame_;
    empty_path.header.stamp = node_->now();

    if (!costmap_) {
        RCLCPP_ERROR(node_->get_logger(), "Planner is not configured: no costmap");
        return empty_path;
    }

    // Nav2 transforms start and goal into the global frame before calling the planner
    if (start.header.frame_id != global_frame_) {
        RCLCPP_ERROR(node_->get_logger(), "Start pose must be in the %s frame, not %s",
                     global_frame_.c_str(), start.header.frame_id.c_str());
        return empty_path;
    }
    if (goal.header.frame_id != global_frame_) {
        RCLCPP_ERROR(node_->get_logger(), "Goal pose must be in the %s frame, not %s",
                     global_frame_.c_str(), goal.header.frame_id.c_str());
        return empty_path;
    }

    auto path = plan(start.pose, goal.pose, cancel_checker);

    // The grid search gives positions only, so fill in the orientations:
    // each pose faces the next one, and the last pose takes the goal's orientation.
    for (size_t i = 0; i + 1 < path.poses.size(); ++i) {
        const double dx = path.poses[i + 1].pose.position.x - path.poses[i].pose.position.x;
        const double dy = path.poses[i + 1].pose.position.y - path.poses[i].pose.position.y;
        const double yaw = std::atan2(dy, dx);
        path.poses[i].pose.orientation.x = 0.0;
        path.poses[i].pose.orientation.y = 0.0;
        path.poses[i].pose.orientation.z = std::sin(yaw / 2.0);
        path.poses[i].pose.orientation.w = std::cos(yaw / 2.0);
    }
    if (!path.poses.empty())
        path.poses.back().pose.orientation = goal.pose.orientation;

    return path;
}

nav_msgs::msg::Path DijkstraPlanner::plan(
    const geometry_msgs::msg::Pose &start,
    const geometry_msgs::msg::Pose &goal,
    const std::function<bool()> &cancel_checker)
{
    nav_msgs::msg::Path path;
    path.header.frame_id = global_frame_;
    path.header.stamp = node_->now();

    // The costmap is updated from other threads, so hold its lock while planning
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));

    GraphNode start_node = worldToGrid(start);
    GraphNode goal_node = worldToGrid(goal);

    // Validate start and goal before searching
    if (!poseOnMap(start_node)) {
        RCLCPP_ERROR(node_->get_logger(), "Start pose is outside the map");
        return path;
    }
    if (!poseOnMap(goal_node)) {
        RCLCPP_ERROR(node_->get_logger(), "Goal pose is outside the map");
        return path;
    }

    const int goal_value = costmap_->getCost(
        static_cast<unsigned int>(goal_node.x), static_cast<unsigned int>(goal_node.y));
    if (goal_value >= kBlockedCost) {
        RCLCPP_ERROR(node_->get_logger(), "Goal pose is on an occupied or unknown cell");
        return path;
    }

    const std::vector<std::pair<int, int>> explore_directions = {
        {-1, 0}, {1, 0}, {0, -1}, {0, 1}
    };

    const unsigned int width = costmap_->getSizeInCellsX();
    const unsigned int height = costmap_->getSizeInCellsY();
    const size_t cell_count = static_cast<size_t>(width) * height;

    std::vector<int> best_cost(cell_count, std::numeric_limits<int>::max());  // cheapest known cost per cell
    std::vector<bool> closed(cell_count, false);                              // finalized cells (popped)
    std::vector<int> parent(cell_count, -1);                                  // parent cell for path reconstruction

    std::priority_queue<GraphNode, std::vector<GraphNode>, std::greater<GraphNode>> pending_nodes;

    start_node.cost = 0;
    best_cost[poseToCell(start_node)] = 0;
    pending_nodes.push(start_node);

    bool found = false;
    int iteration = 0;

    while (!pending_nodes.empty() && rclcpp::ok())
    {
        // Let Nav2 abort a long search (the checker always returns false on Humble)
        if (++iteration % 1000 == 0 && cancel_checker && cancel_checker()) {
            RCLCPP_INFO(node_->get_logger(), "Planning was cancelled");
            return path;
        }

        GraphNode active_node = pending_nodes.top();
        pending_nodes.pop();

        const unsigned int active_cell = poseToCell(active_node);

        // Skip stale duplicate entries for cells that were already finalized
        if (closed[active_cell])
            continue;
        closed[active_cell] = true;

        if (active_node == goal_node) {
            found = true;
            break;
        }

        for (const auto &dir : explore_directions) {
            GraphNode new_node = active_node + dir;

            if (!poseOnMap(new_node))
                continue;

            const unsigned int cell = poseToCell(new_node);
            if (closed[cell])
                continue;

            const int cell_value = costmap_->getCost(
                static_cast<unsigned int>(new_node.x), static_cast<unsigned int>(new_node.y));
            if (cell_value >= kBlockedCost)
                continue;

            const int new_cost = active_node.cost + 1 + cell_value / kCostWeightDivisor;
            if (new_cost < best_cost[cell]) {  // only keep strictly cheaper routes
                best_cost[cell] = new_cost;
                parent[cell] = static_cast<int>(active_cell);
                new_node.cost = new_cost;
                pending_nodes.push(new_node);
            }
        }
    }

    if (!found)
        return path;  // empty path -> no plan

    // Reconstruct path from goal back to start (start included)
    int cell = static_cast<int>(poseToCell(goal_node));
    while (cell != -1) {
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header = path.header;
        pose_stamped.pose = gridToWorld(
            GraphNode(cell % static_cast<int>(width), cell / static_cast<int>(width)));
        path.poses.push_back(pose_stamped);
        cell = parent[cell];
    }

    std::reverse(path.poses.begin(), path.poses.end());

    nav2_msgs::action::SmoothPath::Goal path_smooth;
    path_smooth.path = path;
    path_smooth.check_for_collisions = false;
    path_smooth.smoother_id = "simple_smoother";
    path_smooth.max_smoothing_duration.sec = 10;

    auto future = smooth_client_->async_send_goal(path_smooth);
    if (future.wait_for(std::chrono::seconds(3)) == std::future_status::ready){
        auto goal_handle = future.get();
        if (goal_handle) {
            auto result_future = smooth_client_->async_get_result(goal_handle);
            if (result_future.wait_for(std::chrono::seconds(3)) == std::future_status::ready) {
                auto result_path = result_future.get();
                if (result_path.code == rclcpp_action::ResultCode::SUCCEEDED) {
                    path = result_path.result->path;
                }
            }
        }
    }
    return path;
}

GraphNode DijkstraPlanner::worldToGrid(const geometry_msgs::msg::Pose &pose)
{
    // floor() so coordinates slightly below the origin map to -1 (off-map), not 0
    int grid_x = static_cast<int>(std::floor(
        (pose.position.x - costmap_->getOriginX()) / costmap_->getResolution()));
    int grid_y = static_cast<int>(std::floor(
        (pose.position.y - costmap_->getOriginY()) / costmap_->getResolution()));

    return GraphNode(grid_x, grid_y);
}

geometry_msgs::msg::Pose DijkstraPlanner::gridToWorld(const GraphNode &node)
{
    geometry_msgs::msg::Pose pose;
    double wx = 0.0;
    double wy = 0.0;
    costmap_->mapToWorld(static_cast<unsigned int>(node.x), static_cast<unsigned int>(node.y), wx, wy);  // cell center
    pose.position.x = wx;
    pose.position.y = wy;
    pose.orientation.w = 1.0;  // overwritten with the real heading in createPlanInternal

    return pose;
}

bool DijkstraPlanner::poseOnMap(const GraphNode &node)
{
    return node.x >= 0 && node.x < static_cast<int>(costmap_->getSizeInCellsX()) &&
           node.y >= 0 && node.y < static_cast<int>(costmap_->getSizeInCellsY());
}

unsigned int DijkstraPlanner::poseToCell(const GraphNode &node)
{
    return static_cast<unsigned int>(node.y) * costmap_->getSizeInCellsX() +
           static_cast<unsigned int>(node.x);
}
}  // namespace fsr_planning

PLUGINLIB_EXPORT_CLASS(fsr_planning::DijkstraPlanner, nav2_core::GlobalPlanner)