#ifndef FSR_PLANNING__A_STAR_PLANNER_HPP_
#define FSR_PLANNING__A_STAR_PLANNER_HPP_

#include <functional>
#include <memory>
#include <string>
#include <utility>

#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/smooth_path.hpp"

namespace fsr_planning
{

struct AStarNode
{
    int x;
    int y;
    int cost;          // cost from the start (g)
    double heuristic;  // estimated cost to the goal (h)

    AStarNode(int in_x, int in_y) : x(in_x), y(in_y), cost(0), heuristic(0.0)
    {
    }

    AStarNode() : AStarNode(0, 0)
    {
    }

    // Priority is f = g + h
    bool operator>(const AStarNode &other) const
    {
        return cost + heuristic > other.cost + other.heuristic;
    }

    bool operator==(const AStarNode &other) const
    {
        return x == other.x && y == other.y;
    }

    AStarNode operator+(const std::pair<int, int> &other) const
    {
        return AStarNode(x + other.first, y + other.second);
    }
};

class AStarPlanner : public nav2_core::GlobalPlanner
{
public:
    AStarPlanner() = default;
    ~AStarPlanner() = default;

    void configure(
        const rclcpp_lifecycle::LifecycleNode::WeakPtr &parent,
        std::string name,
        std::shared_ptr<tf2_ros::Buffer> tf,
        std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

    void cleanup() override;
    void activate() override;
    void deactivate() override;

#ifdef ROS_DISTRO_HUMBLE
    nav_msgs::msg::Path createPlan(
        const geometry_msgs::msg::PoseStamped &start,
        const geometry_msgs::msg::PoseStamped &goal) override;
#else
    nav_msgs::msg::Path createPlan(
        const geometry_msgs::msg::PoseStamped &start,
        const geometry_msgs::msg::PoseStamped &goal,
        std::function<bool()> cancel_checker) override;
#endif

private:
    // Shared by both createPlan overloads
    nav_msgs::msg::Path createPlanInternal(
        const geometry_msgs::msg::PoseStamped &start,
        const geometry_msgs::msg::PoseStamped &goal,
        const std::function<bool()> &cancel_checker);

    nav_msgs::msg::Path plan(
        const geometry_msgs::msg::Pose &start,
        const geometry_msgs::msg::Pose &goal,
        const std::function<bool()> &cancel_checker);

    AStarNode worldToGrid(const geometry_msgs::msg::Pose &pose);
    geometry_msgs::msg::Pose gridToWorld(const AStarNode &node);

    bool poseOnMap(const AStarNode &node);
    unsigned int poseToCell(const AStarNode &node);

    double manhattanDistance(const AStarNode &node, const AStarNode &goal_node);

    std::shared_ptr<tf2_ros::Buffer> tf_;
    rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
    nav2_costmap_2d::Costmap2D *costmap_{nullptr};
    std::string global_frame_;
    std::string name_;

    rclcpp_action::Client<nav2_msgs::action::SmoothPath>::SharedPtr smooth_client_;
};
}  // namespace fsr_planning

#endif  // FSR_PLANNING__A_STAR_PLANNER_HPP_