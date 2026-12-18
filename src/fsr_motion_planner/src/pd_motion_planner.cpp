#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>

#include "fsr_motion_planner/pd_motion_planner.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace fsr_motion_planner
{
namespace
{
// Wrap an angle to [-pi, pi]
double normalizeAngle(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}
}  // namespace

PDMotionPlanner::PDMotionPlanner()
: Node("pd_motion_planner"),
  kp_linear_(2.0), kd_linear_(0.1),
  kp_angular_(2.0), kd_angular_(0.1),
  step_size_(0.2),
  max_linear_velocity_(0.3), max_angular_velocity_(1.0),
  goal_tolerance_(0.1),
  odom_frame_("odom"), base_frame_("base_footprint"),
  prev_distance_error_(0.0), prev_heading_error_(0.0), has_prev_error_(false)
{
    declare_parameter<double>("kp_linear", kp_linear_);
    declare_parameter<double>("kd_linear", kd_linear_);
    declare_parameter<double>("kp_angular", kp_angular_);
    declare_parameter<double>("kd_angular", kd_angular_);
    declare_parameter<double>("step_size", step_size_);
    declare_parameter<double>("max_linear_velocity", max_linear_velocity_);
    declare_parameter<double>("max_angular_velocity", max_angular_velocity_);
    declare_parameter<double>("goal_tolerance", goal_tolerance_);
    declare_parameter<std::string>("odom_frame", odom_frame_);
    declare_parameter<std::string>("base_frame", base_frame_);
    declare_parameter<std::string>("path_topic", "/a_star/path");

    kp_linear_ = get_parameter("kp_linear").as_double();
    kd_linear_ = get_parameter("kd_linear").as_double();
    kp_angular_ = get_parameter("kp_angular").as_double();
    kd_angular_ = get_parameter("kd_angular").as_double();
    step_size_ = get_parameter("step_size").as_double();
    max_linear_velocity_ = get_parameter("max_linear_velocity").as_double();
    max_angular_velocity_ = get_parameter("max_angular_velocity").as_double();
    goal_tolerance_ = get_parameter("goal_tolerance").as_double();
    odom_frame_ = get_parameter("odom_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    const std::string path_topic = get_parameter("path_topic").as_string();

    path_sub_ = create_subscription<nav_msgs::msg::Path>(
        path_topic, 10, std::bind(&PDMotionPlanner::pathCallback, this, std::placeholders::_1));

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    next_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/pd/next_pose", 10);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    control_loop_ = create_wall_timer(
        std::chrono::milliseconds(100), std::bind(&PDMotionPlanner::controlLoop, this));
    last_cycle_time_ = get_clock()->now();
}

void PDMotionPlanner::pathCallback(const nav_msgs::msg::Path::SharedPtr path)
{
    global_plan_ = *path;
    resetControllerState(); 
}

void PDMotionPlanner::resetControllerState()
{
    prev_distance_error_ = 0.0;
    prev_heading_error_ = 0.0;
    has_prev_error_ = false;
}

void PDMotionPlanner::stopRobot()
{
    cmd_pub_->publish(geometry_msgs::msg::Twist());  // all zeros
}

void PDMotionPlanner::controlLoop()
{
    if (global_plan_.poses.empty())
        return;

    geometry_msgs::msg::TransformStamped robot_tf_msg;
    try {
        robot_tf_msg = tf_buffer_->lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &ex) {
        RCLCPP_WARN(get_logger(), "Could not transform: %s", ex.what());
        return;
    }

    if (!transformPlan(robot_tf_msg.header.frame_id)) {
        RCLCPP_ERROR(get_logger(), "Unable to transform plan into the robot's frame");
        return;
    }

    geometry_msgs::msg::PoseStamped robot_pose;
    robot_pose.header.frame_id = robot_tf_msg.header.frame_id;
    robot_pose.pose.position.x = robot_tf_msg.transform.translation.x;
    robot_pose.pose.position.y = robot_tf_msg.transform.translation.y;
    robot_pose.pose.orientation = robot_tf_msg.transform.rotation;

    // Goal check against the final pose of the plan
    const auto &goal = global_plan_.poses.back().pose.position;
    const double goal_distance = std::hypot(
        goal.x - robot_pose.pose.position.x, goal.y - robot_pose.pose.position.y);

    if (goal_distance <= goal_tolerance_) {
        RCLCPP_INFO(get_logger(), "Goal Reached");
        stopRobot();
        global_plan_.poses.clear();
        resetControllerState();
        return;
    }

    auto next_pose = getNextPose(robot_pose);
    next_pose_pub_->publish(next_pose);

    // Express the target in the robot's frame
    tf2::Transform robot_tf, next_pose_tf, next_pose_robot_tf;
    tf2::fromMsg(robot_pose.pose, robot_tf);
    tf2::fromMsg(next_pose.pose, next_pose_tf);
    next_pose_robot_tf = robot_tf.inverse() * next_pose_tf;

    const auto &origin = next_pose_robot_tf.getOrigin();
    const double distance_error = std::hypot(origin.getX(), origin.getY());
    const double heading_error = std::atan2(origin.getY(), origin.getX());

    const rclcpp::Time now = get_clock()->now();
    const double dt = (now - last_cycle_time_).seconds();

    double distance_derivative = 0.0;
    double heading_derivative = 0.0;
    if (has_prev_error_ && dt > 1e-3) {
        distance_derivative = (distance_error - prev_distance_error_) / dt;
        heading_derivative = normalizeAngle(heading_error - prev_heading_error_) / dt;
    }

    const double heading_scale = std::max(0.0, std::cos(heading_error));
    const double linear_cmd =
        (kp_linear_ * distance_error + kd_linear_ * distance_derivative) * heading_scale;
    const double angular_cmd =
        kp_angular_ * heading_error + kd_angular_ * heading_derivative;

    geometry_msgs::msg::Twist cmd_vel;
    cmd_vel.linear.x = std::clamp(linear_cmd, 0.0, max_linear_velocity_);
    cmd_vel.angular.z = std::clamp(angular_cmd, -max_angular_velocity_, max_angular_velocity_);
    cmd_pub_->publish(cmd_vel);

    prev_distance_error_ = distance_error;
    prev_heading_error_ = heading_error;
    has_prev_error_ = true;
    last_cycle_time_ = now;
}

bool PDMotionPlanner::transformPlan(const std::string &frame)
{
    if (global_plan_.header.frame_id == frame)
        return true;

    geometry_msgs::msg::TransformStamped transform;
    try {
        transform = tf_buffer_->lookupTransform(
            frame, global_plan_.header.frame_id, tf2::TimePointZero);
    } catch (const tf2::TransformException &ex) {
        RCLCPP_ERROR(get_logger(), "Could not transform plan from frame %s to %s: %s",
                     global_plan_.header.frame_id.c_str(), frame.c_str(), ex.what());
        return false;
    }

    for (auto &pose : global_plan_.poses) {
        geometry_msgs::msg::PoseStamped transformed;
        tf2::doTransform(pose, transformed, transform);
        pose = transformed;
    }

    global_plan_.header.frame_id = frame;
    return true;
}

geometry_msgs::msg::PoseStamped PDMotionPlanner::getNextPose(
    const geometry_msgs::msg::PoseStamped &robot_pose)
{
    auto next_pose = global_plan_.poses.back();

    for (auto pose_it = global_plan_.poses.rbegin(); pose_it != global_plan_.poses.rend(); ++pose_it) {
        const double distance = std::hypot(
            pose_it->pose.position.x - robot_pose.pose.position.x,
            pose_it->pose.position.y - robot_pose.pose.position.y);

        if (distance > step_size_) {
            next_pose = *pose_it;
        } else {
            break;
        }
    }

    return next_pose;
}
}  // namespace fsr_motion_planner

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<fsr_motion_planner::PDMotionPlanner>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}