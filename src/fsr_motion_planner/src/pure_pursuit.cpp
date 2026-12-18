#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>

#include "fsr_motion_planner/pure_pursuit.hpp"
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

PurePursuit::PurePursuit()
: Node("pd_motion_planner"),
  look_ahead_distance_(0.2),
  max_linear_velocity_(0.3), max_angular_velocity_(1.0),
  goal_tolerance_(0.1),
  odom_frame_("odom"), base_frame_("base_footprint")
{
    declare_parameter<double>("max_linear_velocity", max_linear_velocity_);
    declare_parameter<double>("max_angular_velocity", max_angular_velocity_);
    declare_parameter<double>("goal_tolerance", goal_tolerance_);
    declare_parameter<std::string>("odom_frame", odom_frame_);
    declare_parameter<std::string>("base_frame", base_frame_);
    declare_parameter<std::string>("path_topic", "/a_star/path");

    max_linear_velocity_ = get_parameter("max_linear_velocity").as_double();
    max_angular_velocity_ = get_parameter("max_angular_velocity").as_double();
    goal_tolerance_ = get_parameter("goal_tolerance").as_double();
    odom_frame_ = get_parameter("odom_frame").as_string();
    base_frame_ = get_parameter("base_frame").as_string();
    const std::string path_topic = get_parameter("path_topic").as_string();

    path_sub_ = create_subscription<nav_msgs::msg::Path>(
        path_topic, 10, std::bind(&PurePursuit::pathCallback, this, std::placeholders::_1));

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
    carrot_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/pure_pursuit/carrot", 10);

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    control_loop_ = create_wall_timer(
        std::chrono::milliseconds(100), std::bind(&PurePursuit::controlLoop, this));
}

void PurePursuit::pathCallback(const nav_msgs::msg::Path::SharedPtr path)
{
    global_plan_ = *path;
}

void PurePursuit::stopRobot()
{
    cmd_pub_->publish(geometry_msgs::msg::Twist());  // all zeros
}

void PurePursuit::controlLoop()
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
        // resetControllerState();
        return;
    }

    auto carrot_pose = getCarrotPose(robot_pose);
    carrot_pose_pub_->publish(carrot_pose);

    // Express the target in the robot's frame
    tf2::Transform robot_tf, carrot_pose_tf, carrot_pose_robot_tf;
    tf2::fromMsg(robot_pose.pose, robot_tf);
    tf2::fromMsg(carrot_pose.pose, carrot_pose_tf);
    carrot_pose_robot_tf = robot_tf.inverse() * carrot_pose_tf;

    tf2::toMsg(carrot_pose_robot_tf, carrot_pose.pose);
    double curvature = getCurvature(carrot_pose.pose);

    geometry_msgs::msg::Twist cmd_vel;
    cmd_vel.linear.x = max_linear_velocity_;
    cmd_vel.angular.z = curvature * max_angular_velocity_;
    cmd_pub_->publish(cmd_vel);
}

bool PurePursuit::transformPlan(const std::string &frame)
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

geometry_msgs::msg::PoseStamped PurePursuit::getCarrotPose(
    const geometry_msgs::msg::PoseStamped &robot_pose)
{
    auto carrot_pose = global_plan_.poses.back();

    for (auto pose_it = global_plan_.poses.rbegin(); pose_it != global_plan_.poses.rend(); ++pose_it) {
        const double distance = std::hypot(
            pose_it->pose.position.x - robot_pose.pose.position.x,
            pose_it->pose.position.y - robot_pose.pose.position.y);

        if (distance > look_ahead_distance_) {
            carrot_pose = *pose_it;
        } else {
            break;
        }
    }

    return carrot_pose;
}

double PurePursuit::getCurvature(const geometry_msgs::msg::Pose &carrot_pose)
{
    const double L_squared = (carrot_pose.position.x * carrot_pose.position.x) + (carrot_pose.position.x * carrot_pose.position.x);
    
    if (L_squared > 0.001) {
        return 2.0 * carrot_pose.position.y / L_squared;
    } else {
        return 0.0;
    }
}
}  // namespace fsr_motion_planner

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<fsr_motion_planner::PurePursuit>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}