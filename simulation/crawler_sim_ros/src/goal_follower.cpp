// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

// Drives the crawler to a goal clicked with the rviz "2D Goal Pose" tool.
//
// With the rviz fixed frame set to "hull", rviz projects the click onto the hull plate, so the
// goal arrives directly in hull coordinates. The control law lives in goal_controller.hpp
// (ROS independent, tested in closed loop against the simulator). It uses the simulator's
// ground-truth odometry; there is no estimator in the loop yet.

#include <cmath>
#include <optional>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "crawler_sim_ros/goal_controller.hpp"

namespace
{
double yawOf(const geometry_msgs::msg::Quaternion& q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

class GoalFollower : public rclcpp::Node
{
public:
  GoalFollower() : Node("crawler_goal_follower")
  {
    crawler_sim_ros::GoalController::Params p;
    p.max_linear_speed = declare_parameter<double>("max_linear_speed", p.max_linear_speed);
    p.max_angular_speed = declare_parameter<double>("max_angular_speed", p.max_angular_speed);
    p.k_linear = declare_parameter<double>("k_linear", p.k_linear);
    p.k_angular = declare_parameter<double>("k_angular", p.k_angular);
    p.position_tolerance = declare_parameter<double>("position_tolerance", p.position_tolerance);
    p.yaw_tolerance = declare_parameter<double>("yaw_tolerance", p.yaw_tolerance);
    p.approach_distance = declare_parameter<double>("approach_distance", p.approach_distance);
    p.near_radius = declare_parameter<double>("near_radius", p.near_radius);
    ctrl_ = crawler_sim_ros::GoalController(p);
    const double rate = declare_parameter<double>("rate", 20.0);

    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        "goal_pose", 10, [this](const geometry_msgs::msg::PoseStamped& g) { onGoal(g); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "truth/odom", 10, [this](const nav_msgs::msg::Odometry& o) { odom_ = o; });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]() { step(); });
  }

private:
  void onGoal(const geometry_msgs::msg::PoseStamped& g)
  {
    if (g.header.frame_id != "hull") {
      RCLCPP_WARN(get_logger(), "goal in frame '%s' ignored: set the rviz fixed frame to 'hull'",
                  g.header.frame_id.c_str());
      return;
    }
    if (!odom_) {
      RCLCPP_WARN(get_logger(), "no truth/odom yet, goal ignored");
      return;
    }
    const auto& p = odom_->pose.pose.position;
    ctrl_.setGoal(g.pose.position.x, g.pose.position.y, yawOf(g.pose.orientation), p.x, p.y);
    RCLCPP_INFO(get_logger(), "new goal (%.2f, %.2f, %.0f deg)%s", g.pose.position.x, g.pose.position.y,
                yawOf(g.pose.orientation) * 180.0 / M_PI,
                ctrl_.phase() == crawler_sim_ros::GoalController::Phase::kPreGoal ? " via pre-goal" : "");
  }

  void step()
  {
    if (!ctrl_.active() || !odom_) return;
    const auto& p = odom_->pose.pose;
    const auto cmd = ctrl_.update(p.position.x, p.position.y, yawOf(p.orientation));
    geometry_msgs::msg::Twist t;
    t.linear.x = cmd.v;
    t.angular.z = cmd.w;
    cmd_pub_->publish(t);
    if (!ctrl_.active()) {
      RCLCPP_INFO(get_logger(), "goal reached");
    }
  }

  crawler_sim_ros::GoalController ctrl_;
  std::optional<nav_msgs::msg::Odometry> odom_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GoalFollower>());
  rclcpp::shutdown();
  return 0;
}
