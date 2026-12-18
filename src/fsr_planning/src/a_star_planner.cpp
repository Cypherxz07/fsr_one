#include "fsr_planning/a_star_planner.hpp"
#include "rmw/qos_profiles.h"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

namespace fsr_planning
{
namespace
{
// Costmap cells with a value outside [0, kMaxTraversableCost] are treated as blocked.
// -1 means unknown and 100 means lethal. Lower this to 98 if your robot is not circular
// and you want to avoid the "inscribed" cells (99) as well.
constexpr int kMaxTraversableCost = 99;
}  // namespace

AStarPlanner::AStarPlanner() : Node("a_star_node")
{
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    rclcpp::QoS map_qos(10);
    map_qos.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/costmap/costmap", map_qos, std::bind(&AStarPlanner::mapCallback, this, std::placeholders::_1));

    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_pose", 10, std::bind(&AStarPlanner::goalCallback, this, std::placeholders::_1));

    path_pub_ = create_publisher<nav_msgs::msg::Path>("/a_star/path", 10);
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/a_star/visited_map", 10);
}

void AStarPlanner::mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr map)
{
    map_ = map;
    visited_map_.header.frame_id = map->header.frame_id;
    visited_map_.header.stamp = now();
    visited_map_.info = map->info;
    visited_map_.data = std::vector<int8_t>(visited_map_.info.height * visited_map_.info.width, -1);
}

void AStarPlanner::goalCallback(const geometry_msgs::msg::PoseStamped::SharedPtr pose)
{
    if (!map_) {
        RCLCPP_ERROR(get_logger(), "No map received");
        return;
    }

    visited_map_.data = std::vector<int8_t>(visited_map_.info.height * visited_map_.info.width, -1);

    // Robot pose in the costmap's frame
    geometry_msgs::msg::TransformStamped map_to_base_tf;
    try {
        map_to_base_tf = tf_buffer_->lookupTransform(
            map_->header.frame_id, "base_footprint", tf2::TimePointZero);
    } catch (const tf2::TransformException &ex) {
        RCLCPP_ERROR(get_logger(), "Could not transform from %s to base_footprint: %s",
                     map_->header.frame_id.c_str(), ex.what());
        return;
    }

    geometry_msgs::msg::Pose map_to_base_pose;
    map_to_base_pose.position.x = map_to_base_tf.transform.translation.x;
    map_to_base_pose.position.y = map_to_base_tf.transform.translation.y;
    map_to_base_pose.orientation = map_to_base_tf.transform.rotation;

    // Goal pose in the costmap's frame (an empty frame_id is assumed to already match)
    geometry_msgs::msg::Pose goal_pose = pose->pose;
    if (!pose->header.frame_id.empty() && pose->header.frame_id != map_->header.frame_id) {
        try {
            auto goal_tf = tf_buffer_->lookupTransform(
                map_->header.frame_id, pose->header.frame_id, tf2::TimePointZero);
            geometry_msgs::msg::PoseStamped goal_in_map;
            tf2::doTransform(*pose, goal_in_map, goal_tf);
            goal_pose = goal_in_map.pose;
        } catch (const tf2::TransformException &ex) {
            RCLCPP_ERROR(get_logger(), "Could not transform goal from %s to %s: %s",
                         pose->header.frame_id.c_str(), map_->header.frame_id.c_str(), ex.what());
            return;
        }
    }

    auto path = plan(map_to_base_pose, goal_pose);
    if (!path.poses.empty()) {
        RCLCPP_INFO(get_logger(), "Shortest path found");
        path_pub_->publish(path);
    } else {
        RCLCPP_WARN(get_logger(), "No path found to the goal!");
    }
}

nav_msgs::msg::Path AStarPlanner::plan(const geometry_msgs::msg::Pose &start,
                                       const geometry_msgs::msg::Pose &goal)
{
    nav_msgs::msg::Path path;
    path.header.frame_id = map_->header.frame_id;
    path.header.stamp = now();

    GraphNode start_node = worldToGrid(start);
    GraphNode goal_node = worldToGrid(goal);

    // Validate start and goal before searching
    if (!poseOnMap(start_node)) {
        RCLCPP_ERROR(get_logger(), "Start pose is outside the map");
        return path;
    }
    if (!poseOnMap(goal_node)) {
        RCLCPP_ERROR(get_logger(), "Goal pose is outside the map");
        return path;
    }

    const int goal_value = map_->data[poseToCell(goal_node)];
    if (goal_value < 0 || goal_value > kMaxTraversableCost) {
        RCLCPP_ERROR(get_logger(), "Goal pose is on an occupied or unknown cell");
        return path;
    }

    const std::vector<std::pair<int, int>> explore_directions = {
        {-1, 0}, {1, 0}, {0, -1}, {0, 1}
    };

    const size_t cell_count = static_cast<size_t>(map_->info.width) * map_->info.height;
    std::vector<int> best_cost(cell_count, std::numeric_limits<int>::max());  // cheapest known cost per cell
    std::vector<bool> closed(cell_count, false);                              // finalized cells (popped)
    std::vector<int> parent(cell_count, -1);                                  // parent cell for path reconstruction

    // Ordered by cost + heuristic (GraphNode's operator> must compare cost + heuristic for this to be A*)
    std::priority_queue<GraphNode, std::vector<GraphNode>, std::greater<GraphNode>> pending_nodes;

    start_node.cost = 0;
    start_node.heuristic = manhattanDistance(start_node, goal_node);
    best_cost[poseToCell(start_node)] = 0;
    pending_nodes.push(start_node);

    bool found = false;
    int iteration = 0;

    while (!pending_nodes.empty() && rclcpp::ok())
    {
        GraphNode active_node = pending_nodes.top();
        pending_nodes.pop();

        const unsigned int active_cell = poseToCell(active_node);

        // A cell can be pushed several times if a cheaper route is found later.
        // Skip the stale, more expensive entries once the cell is already finalized.
        if (closed[active_cell])
            continue;
        closed[active_cell] = true;
        visited_map_.data[active_cell] = 10;

        if (active_node == goal_node) {
            found = true;
            break;
        }

        for (const auto &dir : explore_directions) {
            GraphNode new_node = active_node + dir;

            if (!poseOnMap(new_node))
                continue;

            const unsigned int cell = poseToCell(new_node);
            const int cell_value = map_->data[cell];

            if (closed[cell] || cell_value < 0 || cell_value > kMaxTraversableCost)
                continue;

            // Every step costs at least 1, so the Manhattan heuristic never overestimates
            const int new_cost = active_node.cost + 1 + cell_value;
            if (new_cost < best_cost[cell]) {  // only keep strictly cheaper routes
                best_cost[cell] = new_cost;
                parent[cell] = static_cast<int>(active_cell);
                new_node.cost = new_cost;
                new_node.heuristic = manhattanDistance(new_node, goal_node);
                pending_nodes.push(new_node);
            }
        }

        // Publish periodically instead of every iteration
        if (++iteration % 100 == 0) {
            visited_map_.header.stamp = now();
            map_pub_->publish(visited_map_);
        }
    }

    visited_map_.header.stamp = now();
    map_pub_->publish(visited_map_);

    if (!found)
        return path;  // empty path -> caller reports "No path found"

    // Reconstruct path from goal back to start (start included)
    const int width = static_cast<int>(map_->info.width);
    int cell = static_cast<int>(poseToCell(goal_node));
    while (cell != -1) {
        geometry_msgs::msg::PoseStamped pose_stamped;
        pose_stamped.header = path.header;
        pose_stamped.pose = gridToWorld(GraphNode(cell % width, cell / width));
        path.poses.push_back(pose_stamped);
        cell = parent[cell];
    }

    std::reverse(path.poses.begin(), path.poses.end());
    return path;
}

GraphNode AStarPlanner::worldToGrid(const geometry_msgs::msg::Pose &pose)
{
    int grid_x = static_cast<int>(std::floor(
        (pose.position.x - map_->info.origin.position.x) / map_->info.resolution));
    int grid_y = static_cast<int>(std::floor(
        (pose.position.y - map_->info.origin.position.y) / map_->info.resolution));

    return GraphNode(grid_x, grid_y);
}

geometry_msgs::msg::Pose AStarPlanner::gridToWorld(const GraphNode &node)
{
    geometry_msgs::msg::Pose pose;
    pose.position.x = node.x * map_->info.resolution + map_->info.origin.position.x;
    pose.position.y = node.y * map_->info.resolution + map_->info.origin.position.y;
    pose.orientation.w = 1.0;  // valid identity quaternion

    return pose;
}

bool AStarPlanner::poseOnMap(const GraphNode &node)
{
    return node.x >= 0 && node.x < static_cast<int>(map_->info.width) &&
           node.y >= 0 && node.y < static_cast<int>(map_->info.height);
}

unsigned int AStarPlanner::poseToCell(const GraphNode &node)
{
    return node.y * map_->info.width + node.x;
}

double AStarPlanner::manhattanDistance(const GraphNode &node, const GraphNode &goal)
{
    return std::abs(node.x - goal.x) + std::abs(node.y - goal.y);
}
}  // namespace fsr_planning

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<fsr_planning::AStarPlanner>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}