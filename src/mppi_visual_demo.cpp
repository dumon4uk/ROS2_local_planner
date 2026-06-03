// Copyright 2026 student
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "mppi_controller/mppi.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace mppi_controller
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

geometry_msgs::msg::Quaternion yawToQuaternion(const double yaw)
{
  tf2::Quaternion quaternion;
  quaternion.setRPY(0.0, 0.0, yaw);
  geometry_msgs::msg::Quaternion msg;
  msg.x = quaternion.x();
  msg.y = quaternion.y();
  msg.z = quaternion.z();
  msg.w = quaternion.w();
  return msg;
}

double normalizeAngle(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}
}  // namespace

class MPPIVisualDemo : public rclcpp::Node
{
public:
  MPPIVisualDemo()
  : Node("mppi_visual_demo"),
    tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(*this))
  {
    MPPIParameters parameters;
    parameters.batch_size = 1000;
    parameters.time_steps = 45;
    parameters.model_dt = 0.05;
    parameters.vx_min = 0.0;
    parameters.vx_max = 0.75;
    parameters.wz_max = 1.6;
    parameters.vx_std = 0.22;
    parameters.wz_std = 0.55;
    parameters.path_weight = 7.0;
    parameters.goal_weight = 12.0;
    parameters.heading_weight = 1.2;
    parameters.obstacle_weight = 35.0;
    parameters.smooth_weight = 0.2;
    optimizer_.setParameters(parameters);

    createPlan();

    path_pub_ = create_publisher<nav_msgs::msg::Path>("mppi_demo/global_path", 1);
    trajectory_pub_ = create_publisher<nav_msgs::msg::Path>("mppi_demo/best_trajectory", 1);
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "mppi_demo/markers", 1);
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);

    timer_ = create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&MPPIVisualDemo::onTimer, this));

    RCLCPP_INFO(
      get_logger(),
      "MPPI visual demo started. Open RViz with fixed frame 'odom'.");
  }

private:
  void createPlan()
  {
    path_.clear();
    for (int i = 0; i <= 160; ++i) {
      const double t = static_cast<double>(i) / 160.0;
      const double x = 6.0 * t;
      const double y = 0.85 * std::sin(2.0 * kPi * t);
      const double next_t = std::min(1.0, t + 1.0 / 160.0);
      const double next_x = 6.0 * next_t;
      const double next_y = 0.85 * std::sin(2.0 * kPi * next_t);
      path_.push_back({x, y, std::atan2(next_y - y, next_x - x)});
    }
  }

  void onTimer()
  {
    const auto now = get_clock()->now();
    const auto result = optimizer_.computeCommand(
      state_, current_control_, path_,
      [this](const double x, const double y) {
        return obstacleCost(x, y);
      });

    current_control_ = result.command;
    state_.x += current_control_.vx * std::cos(state_.theta) * 0.05;
    state_.y += current_control_.vx * std::sin(state_.theta) * 0.05;
    state_.theta = normalizeAngle(state_.theta + current_control_.wz * 0.05);

    publishTf(now);
    publishOdom(now);
    publishCmd();
    publishPath(now);
    publishTrajectory(now, result.best_trajectory);
    publishMarkers(now);

    if (std::hypot(state_.x - path_.back().x, state_.y - path_.back().y) < 0.18) {
      state_ = State{};
      current_control_ = Control{};
      optimizer_.reset();
    }
  }

  double obstacleCost(const double x, const double y) const
  {
    double cost = 0.0;
    for (const auto & obstacle : obstacles_) {
      const double distance = std::hypot(x - obstacle.x, y - obstacle.y);
      if (distance < obstacle.radius) {
        return 1.0;
      }
      const double inflated = obstacle.radius + 0.45;
      if (distance < inflated) {
        cost = std::max(cost, (inflated - distance) / (inflated - obstacle.radius));
      }
    }
    return cost;
  }

  void publishTf(const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = stamp;
    transform.header.frame_id = "odom";
    transform.child_frame_id = "base_link";
    transform.transform.translation.x = state_.x;
    transform.transform.translation.y = state_.y;
    transform.transform.rotation = yawToQuaternion(state_.theta);
    tf_broadcaster_->sendTransform(transform);
  }

  void publishOdom(const rclcpp::Time & stamp)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = state_.x;
    odom.pose.pose.position.y = state_.y;
    odom.pose.pose.orientation = yawToQuaternion(state_.theta);
    odom.twist.twist.linear.x = current_control_.vx;
    odom.twist.twist.angular.z = current_control_.wz;
    odom_pub_->publish(odom);
  }

  void publishCmd()
  {
    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = current_control_.vx;
    cmd.angular.z = current_control_.wz;
    cmd_pub_->publish(cmd);
  }

  void publishPath(const rclcpp::Time & stamp)
  {
    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = stamp;
    path_msg.header.frame_id = "odom";
    for (const auto & point : path_) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path_msg.header;
      pose.pose.position.x = point.x;
      pose.pose.position.y = point.y;
      pose.pose.orientation = yawToQuaternion(point.theta);
      path_msg.poses.push_back(pose);
    }
    path_pub_->publish(path_msg);
  }

  void publishTrajectory(const rclcpp::Time & stamp, const std::vector<State> & trajectory)
  {
    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = stamp;
    path_msg.header.frame_id = "odom";
    for (const auto & state : trajectory) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path_msg.header;
      pose.pose.position.x = state.x;
      pose.pose.position.y = state.y;
      pose.pose.orientation = yawToQuaternion(state.theta);
      path_msg.poses.push_back(pose);
    }
    trajectory_pub_->publish(path_msg);
  }

  visualization_msgs::msg::Marker makeMarker(
    const rclcpp::Time & stamp,
    const int id,
    const std::string & ns,
    const int type) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header.stamp = stamp;
    marker.header.frame_id = "odom";
    marker.ns = ns;
    marker.id = id;
    marker.type = type;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    return marker;
  }

  void publishMarkers(const rclcpp::Time & stamp)
  {
    visualization_msgs::msg::MarkerArray markers;

    auto robot = makeMarker(stamp, 0, "robot", visualization_msgs::msg::Marker::ARROW);
    robot.pose.position.x = state_.x;
    robot.pose.position.y = state_.y;
    robot.pose.position.z = 0.08;
    robot.pose.orientation = yawToQuaternion(state_.theta);
    robot.scale.x = 0.55;
    robot.scale.y = 0.18;
    robot.scale.z = 0.18;
    robot.color.r = 0.05;
    robot.color.g = 0.55;
    robot.color.b = 1.0;
    robot.color.a = 1.0;
    markers.markers.push_back(robot);

    auto goal = makeMarker(stamp, 1, "goal", visualization_msgs::msg::Marker::SPHERE);
    goal.pose.position.x = path_.back().x;
    goal.pose.position.y = path_.back().y;
    goal.pose.position.z = 0.08;
    goal.scale.x = 0.28;
    goal.scale.y = 0.28;
    goal.scale.z = 0.28;
    goal.color.r = 0.0;
    goal.color.g = 0.85;
    goal.color.b = 0.25;
    goal.color.a = 1.0;
    markers.markers.push_back(goal);

    int id = 10;
    for (const auto & obstacle : obstacles_) {
      auto marker = makeMarker(stamp, id++, "obstacles", visualization_msgs::msg::Marker::CYLINDER);
      marker.pose.position.x = obstacle.x;
      marker.pose.position.y = obstacle.y;
      marker.pose.position.z = 0.06;
      marker.scale.x = obstacle.radius * 2.0;
      marker.scale.y = obstacle.radius * 2.0;
      marker.scale.z = 0.12;
      marker.color.r = 0.95;
      marker.color.g = 0.12;
      marker.color.b = 0.10;
      marker.color.a = 0.8;
      markers.markers.push_back(marker);
    }

    marker_pub_->publish(markers);
  }

  struct Obstacle
  {
    double x;
    double y;
    double radius;
  };

  MPPI optimizer_;
  State state_;
  Control current_control_;
  std::vector<PathPoint> path_;
  std::vector<Obstacle> obstacles_{{1.6, 0.15, 0.28}, {3.15, -0.55, 0.35}, {4.65, 0.35, 0.30}};

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace mppi_controller

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mppi_controller::MPPIVisualDemo>());
  rclcpp::shutdown();
  return 0;
}
