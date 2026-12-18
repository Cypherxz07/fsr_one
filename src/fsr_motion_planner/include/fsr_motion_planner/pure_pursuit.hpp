#ifndef FSR_MOTION_PLANNER__PD_MOTION_PLANNER_HPP_
#define FSR_MOTION_PLANNER__PD_MOTION_PLANNER_HPP_

#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace fsr_motion_planner
{
class PurePursuit : public rclcpp::Node
{
public:
    PurePursuit();

private:
    void pathCallback(const nav_msgs::msg::Path::SharedPtr path);
    void controlLoop();
    bool transformPlan(const std::string &frame);
    geometry_msgs::msg::PoseStamped getCarrotPose(const geometry_msgs::msg::PoseStamped &robot_pose);
    void stopRobot();
    void resetControllerState();

    double look_ahead_distance_;
    double max_linear_velocity_;
    double max_angular_velocity_;
    double goal_tolerance_;
    std::string odom_frame_;
    std::string base_frame_;


    rclcpp::Time last_cycle_time_;

    nav_msgs::msg::Path global_plan_;

    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr carrot_pose_pub_;
    rclcpp::TimerBase::SharedPtr control_loop_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;


    double getCurvature(const geometry_msgs::msg::Pose &carrot_pose);
};
}  // namespace fsr_motion_planner

#endif  // FSR_MOTION_PLANNER__PD_MOTION_PLANNER_HPP_