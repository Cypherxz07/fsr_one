#ifndef FSR_PLANNING__DIJKSTRA_PLANNER_HPP_
#define FSR_PLANNING__DIJKSTRA_PLANNER_HPP_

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

struct GraphNode
{
    int x;
    int y;
    int cost;

    GraphNode(int in_x, int in_y) : x(in_x), y(in_y), cost(0)
    {
    }

    GraphNode() : GraphNode(0, 0)
    {
    }

    bool operator>(const GraphNode &other) const
    {
        return cost > other.cost;
    }

    bool operator==(const GraphNode &other) const
    {
        return x == other.x && y == other.y;
    }

    GraphNode operator+(const std::pair<int, int> &other) const
    {
        return GraphNode(x + other.first, y + other.second);
    }
};

class DijkstraPlanner : public nav2_core::GlobalPlanner
{
public:
    DijkstraPlanner() = default;
    ~DijkstraPlanner() = default;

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

    GraphNode worldToGrid(const geometry_msgs::msg::Pose &pose);
    geometry_msgs::msg::Pose gridToWorld(const GraphNode &node);

    bool poseOnMap(const GraphNode &node);
    unsigned int poseToCell(const GraphNode &node);

    std::shared_ptr<tf2_ros::Buffer> tf_;
    rclcpp_lifecycle::LifecycleNode::SharedPtr node_;  // was nav2_util::LifecycleNode, which parent.lock() can't convert to
    nav2_costmap_2d::Costmap2D *costmap_{nullptr};
    std::string global_frame_;
    std::string name_;

    rclcpp_action::Client<nav2_msgs::action::SmoothPath>::SharedPtr smooth_client_;
};
}  // namespace fsr_planning

#endif  // FSR_PLANNING__DIJKSTRA_PLANNER_HPP_