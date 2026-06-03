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

#ifndef MPPI_CONTROLLER__MPPI_CONTROLLER_HPP_
#define MPPI_CONTROLLER__MPPI_CONTROLLER_HPP_

#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "mppi_controller/mppi.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"

namespace mppi_controller
{

class MPPIController : public nav2_core::Controller
{
public:
  MPPIController() = default;
  ~MPPIController() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;
  void reset() override;

private:
  void declareParameters();
  void readParameters();
  std::vector<PathPoint> transformAndPrunePlan(const geometry_msgs::msg::PoseStamped & pose);
  geometry_msgs::msg::PoseStamped transformPose(
    const geometry_msgs::msg::PoseStamped & pose,
    const std::string & target_frame) const;
  Control computeStabilizedCommand(
    const geometry_msgs::msg::PoseStamped & pose,
    const std::vector<PathPoint> & local_path,
    double goal_distance) const;
  double costmapCost(double x, double y) const;

  rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
  std::string plugin_name_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2_costmap_2d::Costmap2D * costmap_{nullptr};
  rclcpp::Logger logger_{rclcpp::get_logger("MPPIController")};
  rclcpp::Clock::SharedPtr clock_;

  MPPIParameters parameters_;
  MPPI optimizer_;
  nav_msgs::msg::Path global_plan_;
  double configured_vx_max_{0.6};
  bool use_stabilized_command_{true};
  double lookahead_distance_{0.45};
  double rotate_to_path_threshold_{0.70};
  double stabilized_k_linear_{0.45};
  double stabilized_k_angular_{1.8};
  double stabilized_min_linear_velocity_{0.05};
  double stabilized_slowdown_radius_{0.60};
  double stabilized_obstacle_slowdown_cost_{0.35};
  double stabilized_obstacle_stop_cost_{0.75};
  double stabilized_obstacle_probe_distance_{0.40};
  bool active_{false};
};

}  // namespace mppi_controller

#endif  // MPPI_CONTROLLER__MPPI_CONTROLLER_HPP_
