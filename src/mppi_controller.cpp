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

#include "mppi_controller/mppi_controller.hpp"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <mutex>
#include <stdexcept>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace mppi_controller
{
namespace
{
constexpr double kPi = 3.14159265358979323846;

double pathYaw(const geometry_msgs::msg::PoseStamped & pose)
{
  return tf2::getYaw(pose.pose.orientation);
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

double clamp(double value, double min_value, double max_value)
{
  return std::min(std::max(value, min_value), max_value);
}
}  // namespace

void MPPIController::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  if (!node_) {
    throw std::runtime_error("Failed to lock lifecycle node in MPPIController::configure");
  }

  plugin_name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  logger_ = node_->get_logger();
  clock_ = node_->get_clock();

  declareParameters();
  readParameters();
  configured_vx_max_ = parameters_.vx_max;
  optimizer_.setParameters(parameters_);

  RCLCPP_INFO(
    logger_,
    "Configured MPPI controller '%s' with %d samples, %d horizon steps, stabilized mode %s",
    plugin_name_.c_str(), parameters_.batch_size, parameters_.time_steps,
    use_stabilized_command_ ? "enabled" : "disabled");
}

void MPPIController::cleanup()
{
  global_plan_ = nav_msgs::msg::Path();
  active_ = false;
}

void MPPIController::activate()
{
  active_ = true;
}

void MPPIController::deactivate()
{
  active_ = false;
}

void MPPIController::setPlan(const nav_msgs::msg::Path & path)
{
  global_plan_ = path;
  optimizer_.reset();
}

geometry_msgs::msg::TwistStamped MPPIController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * /* goal_checker */)
{
  if (!active_) {
    RCLCPP_DEBUG(logger_, "MPPI controller called while inactive");
  }

  auto local_path = transformAndPrunePlan(pose);
  geometry_msgs::msg::TwistStamped command;
  command.header.stamp = clock_->now();
  command.header.frame_id = pose.header.frame_id;

  if (local_path.empty()) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 2000, "MPPI received an empty transformed plan");
    return command;
  }

  double goal_distance = std::hypot(
    pose.pose.position.x - local_path.back().x,
    pose.pose.position.y - local_path.back().y);
  if (!global_plan_.poses.empty()) {
    try {
      const auto transformed_goal = transformPose(global_plan_.poses.back(), pose.header.frame_id);
      goal_distance = std::hypot(
        pose.pose.position.x - transformed_goal.pose.position.x,
        pose.pose.position.y - transformed_goal.pose.position.y);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000, "Failed to transform final goal pose: %s", ex.what());
    }
  }
  if (goal_distance <= parameters_.goal_tolerance) {
    optimizer_.reset();
    return command;
  }

  if (use_stabilized_command_) {
    const auto stabilized_command = computeStabilizedCommand(pose, local_path, goal_distance);
    command.twist.linear.x = stabilized_command.vx;
    command.twist.angular.z = stabilized_command.wz;
    return command;
  }

  State state{
    pose.pose.position.x,
    pose.pose.position.y,
    tf2::getYaw(pose.pose.orientation)};
  Control current_velocity{velocity.linear.x, velocity.angular.z};

  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
  auto result = optimizer_.computeCommand(
    state, current_velocity, local_path,
    [this](double x, double y) {
      return costmapCost(x, y);
    });

  command.twist.linear.x = result.command.vx;
  command.twist.angular.z = result.command.wz;
  return command;
}

void MPPIController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (speed_limit <= 0.0) {
    parameters_.vx_max = configured_vx_max_;
  } else if (percentage) {
    parameters_.vx_max = configured_vx_max_ * clamp(speed_limit / 100.0, 0.0, 1.0);
  } else {
    parameters_.vx_max = std::min(configured_vx_max_, speed_limit);
  }

  optimizer_.setParameters(parameters_);
}

void MPPIController::reset()
{
  optimizer_.reset();
}

void MPPIController::declareParameters()
{
  const std::string prefix = plugin_name_ + ".";
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "batch_size", rclcpp::ParameterValue(parameters_.batch_size));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "time_steps", rclcpp::ParameterValue(parameters_.time_steps));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "model_dt", rclcpp::ParameterValue(parameters_.model_dt));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "temperature", rclcpp::ParameterValue(parameters_.temperature));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "gamma", rclcpp::ParameterValue(parameters_.gamma));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "vx_std", rclcpp::ParameterValue(parameters_.vx_std));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "wz_std", rclcpp::ParameterValue(parameters_.wz_std));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "vx_max", rclcpp::ParameterValue(parameters_.vx_max));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "vx_min", rclcpp::ParameterValue(parameters_.vx_min));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "wz_max", rclcpp::ParameterValue(parameters_.wz_max));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "path_weight", rclcpp::ParameterValue(parameters_.path_weight));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "goal_weight", rclcpp::ParameterValue(parameters_.goal_weight));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "heading_weight", rclcpp::ParameterValue(parameters_.heading_weight));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "obstacle_weight", rclcpp::ParameterValue(parameters_.obstacle_weight));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "control_weight", rclcpp::ParameterValue(parameters_.control_weight));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "smooth_weight", rclcpp::ParameterValue(parameters_.smooth_weight));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "prune_distance", rclcpp::ParameterValue(parameters_.prune_distance));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "goal_tolerance", rclcpp::ParameterValue(parameters_.goal_tolerance));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "max_costmap_cost", rclcpp::ParameterValue(parameters_.max_costmap_cost));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "use_stabilized_command", rclcpp::ParameterValue(use_stabilized_command_));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "lookahead_distance", rclcpp::ParameterValue(lookahead_distance_));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "rotate_to_path_threshold",
    rclcpp::ParameterValue(rotate_to_path_threshold_));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "stabilized_k_linear", rclcpp::ParameterValue(stabilized_k_linear_));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "stabilized_k_angular", rclcpp::ParameterValue(stabilized_k_angular_));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "stabilized_min_linear_velocity",
    rclcpp::ParameterValue(stabilized_min_linear_velocity_));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "stabilized_slowdown_radius",
    rclcpp::ParameterValue(stabilized_slowdown_radius_));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "stabilized_obstacle_slowdown_cost",
    rclcpp::ParameterValue(stabilized_obstacle_slowdown_cost_));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "stabilized_obstacle_stop_cost",
    rclcpp::ParameterValue(stabilized_obstacle_stop_cost_));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "stabilized_obstacle_probe_distance",
    rclcpp::ParameterValue(stabilized_obstacle_probe_distance_));
}

void MPPIController::readParameters()
{
  const std::string prefix = plugin_name_ + ".";
  node_->get_parameter(prefix + "batch_size", parameters_.batch_size);
  node_->get_parameter(prefix + "time_steps", parameters_.time_steps);
  node_->get_parameter(prefix + "model_dt", parameters_.model_dt);
  node_->get_parameter(prefix + "temperature", parameters_.temperature);
  node_->get_parameter(prefix + "gamma", parameters_.gamma);
  node_->get_parameter(prefix + "vx_std", parameters_.vx_std);
  node_->get_parameter(prefix + "wz_std", parameters_.wz_std);
  node_->get_parameter(prefix + "vx_max", parameters_.vx_max);
  node_->get_parameter(prefix + "vx_min", parameters_.vx_min);
  node_->get_parameter(prefix + "wz_max", parameters_.wz_max);
  node_->get_parameter(prefix + "path_weight", parameters_.path_weight);
  node_->get_parameter(prefix + "goal_weight", parameters_.goal_weight);
  node_->get_parameter(prefix + "heading_weight", parameters_.heading_weight);
  node_->get_parameter(prefix + "obstacle_weight", parameters_.obstacle_weight);
  node_->get_parameter(prefix + "control_weight", parameters_.control_weight);
  node_->get_parameter(prefix + "smooth_weight", parameters_.smooth_weight);
  node_->get_parameter(prefix + "prune_distance", parameters_.prune_distance);
  node_->get_parameter(prefix + "goal_tolerance", parameters_.goal_tolerance);
  node_->get_parameter(prefix + "max_costmap_cost", parameters_.max_costmap_cost);
  node_->get_parameter(prefix + "use_stabilized_command", use_stabilized_command_);
  node_->get_parameter(prefix + "lookahead_distance", lookahead_distance_);
  node_->get_parameter(prefix + "rotate_to_path_threshold", rotate_to_path_threshold_);
  node_->get_parameter(prefix + "stabilized_k_linear", stabilized_k_linear_);
  node_->get_parameter(prefix + "stabilized_k_angular", stabilized_k_angular_);
  node_->get_parameter(prefix + "stabilized_min_linear_velocity", stabilized_min_linear_velocity_);
  node_->get_parameter(prefix + "stabilized_slowdown_radius", stabilized_slowdown_radius_);
  node_->get_parameter(
    prefix + "stabilized_obstacle_slowdown_cost", stabilized_obstacle_slowdown_cost_);
  node_->get_parameter(prefix + "stabilized_obstacle_stop_cost", stabilized_obstacle_stop_cost_);
  node_->get_parameter(
    prefix + "stabilized_obstacle_probe_distance", stabilized_obstacle_probe_distance_);

  parameters_.batch_size = std::max(1, parameters_.batch_size);
  parameters_.time_steps = std::max(1, parameters_.time_steps);
  parameters_.model_dt = std::max(1e-3, parameters_.model_dt);
  parameters_.temperature = std::max(1e-6, parameters_.temperature);
  parameters_.vx_std = std::max(1e-6, parameters_.vx_std);
  parameters_.wz_std = std::max(1e-6, parameters_.wz_std);
  parameters_.wz_max = std::abs(parameters_.wz_max);
  if (parameters_.vx_min > parameters_.vx_max) {
    std::swap(parameters_.vx_min, parameters_.vx_max);
  }
  lookahead_distance_ = std::max(0.05, lookahead_distance_);
  rotate_to_path_threshold_ = clamp(rotate_to_path_threshold_, 0.05, kPi);
  stabilized_k_linear_ = std::max(0.0, stabilized_k_linear_);
  stabilized_k_angular_ = std::max(0.0, stabilized_k_angular_);
  stabilized_min_linear_velocity_ = std::max(0.0, stabilized_min_linear_velocity_);
  stabilized_slowdown_radius_ = std::max(parameters_.goal_tolerance, stabilized_slowdown_radius_);
  stabilized_obstacle_slowdown_cost_ = clamp(stabilized_obstacle_slowdown_cost_, 0.0, 1.0);
  stabilized_obstacle_stop_cost_ = clamp(
    stabilized_obstacle_stop_cost_, stabilized_obstacle_slowdown_cost_ + 1e-3, 1.0);
  stabilized_obstacle_probe_distance_ = std::max(0.05, stabilized_obstacle_probe_distance_);
}

std::vector<PathPoint> MPPIController::transformAndPrunePlan(
  const geometry_msgs::msg::PoseStamped & pose)
{
  std::vector<PathPoint> local_path;
  if (global_plan_.poses.empty()) {
    return local_path;
  }

  const std::string target_frame = pose.header.frame_id;
  std::vector<geometry_msgs::msg::PoseStamped> transformed_plan;
  transformed_plan.reserve(global_plan_.poses.size());

  for (const auto & plan_pose : global_plan_.poses) {
    try {
      transformed_plan.push_back(transformPose(plan_pose, target_frame));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        logger_, *clock_, 2000, "Failed to transform global plan pose: %s", ex.what());
    }
  }

  if (transformed_plan.empty()) {
    return local_path;
  }

  const auto closest_pose = std::min_element(
    transformed_plan.begin(), transformed_plan.end(),
    [&pose](const auto & lhs, const auto & rhs) {
      const double lhs_dx = lhs.pose.position.x - pose.pose.position.x;
      const double lhs_dy = lhs.pose.position.y - pose.pose.position.y;
      const double rhs_dx = rhs.pose.position.x - pose.pose.position.x;
      const double rhs_dy = rhs.pose.position.y - pose.pose.position.y;
      return lhs_dx * lhs_dx + lhs_dy * lhs_dy < rhs_dx * rhs_dx + rhs_dy * rhs_dy;
    });

  local_path.reserve(static_cast<std::size_t>(std::distance(closest_pose, transformed_plan.end())));
  for (auto iter = closest_pose; iter != transformed_plan.end(); ++iter) {
    const auto & transformed = *iter;
    const double dx = transformed.pose.position.x - pose.pose.position.x;
    const double dy = transformed.pose.position.y - pose.pose.position.y;
    local_path.push_back(
      {transformed.pose.position.x, transformed.pose.position.y, pathYaw(transformed)});
    if (local_path.size() > 1 && std::hypot(dx, dy) > parameters_.prune_distance) {
      break;
    }
  }

  return local_path;
}

geometry_msgs::msg::PoseStamped MPPIController::transformPose(
  const geometry_msgs::msg::PoseStamped & pose,
  const std::string & target_frame) const
{
  if (target_frame.empty() || pose.header.frame_id == target_frame) {
    return pose;
  }

  return tf_->transform(pose, target_frame, tf2::durationFromSec(0.05));
}

Control MPPIController::computeStabilizedCommand(
  const geometry_msgs::msg::PoseStamped & pose,
  const std::vector<PathPoint> & local_path,
  const double goal_distance) const
{
  if (local_path.empty()) {
    return {};
  }

  const double robot_x = pose.pose.position.x;
  const double robot_y = pose.pose.position.y;
  const double robot_yaw = tf2::getYaw(pose.pose.orientation);

  std::size_t target_index = local_path.size() - 1;
  for (std::size_t i = 0; i < local_path.size(); ++i) {
    const double dx = local_path[i].x - robot_x;
    const double dy = local_path[i].y - robot_y;
    if (std::hypot(dx, dy) >= lookahead_distance_) {
      target_index = i;
      break;
    }
  }

  const auto & target = local_path[target_index];
  const double dx = target.x - robot_x;
  const double dy = target.y - robot_y;
  const double target_distance = std::hypot(dx, dy);
  if (target_distance < 1e-4) {
    return {};
  }

  const double target_heading = std::atan2(dy, dx);
  const double heading_error = normalizeAngle(target_heading - robot_yaw);

  Control command;
  command.wz = clamp(
    stabilized_k_angular_ * heading_error, -parameters_.wz_max, parameters_.wz_max);

  if (std::abs(heading_error) > rotate_to_path_threshold_) {
    command.vx = 0.0;
    return command;
  }

  const double heading_scale = std::max(0.0, std::cos(heading_error));
  const double turn_scale = clamp(
    1.0 - std::abs(heading_error) / rotate_to_path_threshold_, 0.25, 1.0);
  double speed = stabilized_k_linear_ * target_distance * heading_scale * turn_scale;
  if (goal_distance < stabilized_slowdown_radius_) {
    const double slowdown_scale = clamp(goal_distance / stabilized_slowdown_radius_, 0.20, 1.0);
    speed = std::min(speed, parameters_.vx_max * slowdown_scale);
  }

  if (target_distance > 0.05 && goal_distance > parameters_.goal_tolerance) {
    speed = std::max(speed, stabilized_min_linear_velocity_);
  }

  double forward_cost = 0.0;
  if (costmap_ != nullptr) {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
    const double probe_distance = std::min(stabilized_obstacle_probe_distance_, target_distance);
    const double step = std::max(0.05, costmap_->getResolution());
    for (double distance = step; distance <= probe_distance + 1e-9; distance += step) {
      forward_cost = std::max(
        forward_cost,
        costmapCost(
          robot_x + std::cos(robot_yaw) * distance,
          robot_y + std::sin(robot_yaw) * distance));
    }
  }

  if (forward_cost >= stabilized_obstacle_stop_cost_) {
    command.vx = 0.0;
    return command;
  }
  if (forward_cost > stabilized_obstacle_slowdown_cost_) {
    const double cost_scale = clamp(
      (stabilized_obstacle_stop_cost_ - forward_cost) /
      (stabilized_obstacle_stop_cost_ - stabilized_obstacle_slowdown_cost_),
      0.15, 1.0);
    speed *= cost_scale;
  }

  command.vx = clamp(speed, std::max(0.0, parameters_.vx_min), parameters_.vx_max);
  return command;
}

double MPPIController::costmapCost(double x, double y) const
{
  unsigned int mx = 0;
  unsigned int my = 0;
  if (!costmap_->worldToMap(x, y, mx, my)) {
    return 1.0;
  }

  const unsigned char raw_cost = costmap_->getCost(mx, my);
  if (raw_cost == nav2_costmap_2d::NO_INFORMATION) {
    return 1.0;
  }
  if (raw_cost >= nav2_costmap_2d::LETHAL_OBSTACLE) {
    return 1.0;
  }

  return static_cast<double>(raw_cost) / std::max(1.0, parameters_.max_costmap_cost);
}

}  // namespace mppi_controller

PLUGINLIB_EXPORT_CLASS(mppi_controller::MPPIController, nav2_core::Controller)
