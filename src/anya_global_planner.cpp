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

#include "mppi_controller/anya_global_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <queue>
#include <set>
#include <stdexcept>
#include <utility>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace anya_global_planner
{
namespace
{
struct GridMap
{
  int width{0};
  int height{0};
  std::vector<unsigned char> blocked;

  bool inBounds(const int x, const int y) const
  {
    return x >= 0 && x < width && y >= 0 && y < height;
  }

  bool isBlocked(const int x, const int y) const
  {
    return !inBounds(x, y) || blocked[static_cast<std::size_t>(y * width + x)] != 0;
  }
};

struct Point
{
  double x{0.0};
  double y{0.0};
};

struct AnyAngleResult
{
  bool found{false};
  std::vector<Point> path_points;
};

double euclidean(const Point & a, const Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

bool segmentCrossesBlockedInterior(const GridMap & map, const Point & a, const Point & b)
{
  const double eps = 1e-12;
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;

  auto intersectsInterior = [&](const int cx, const int cy) {
      if (!map.isBlocked(cx, cy)) {
        return false;
      }

      const double xmin = static_cast<double>(cx) + eps;
      const double xmax = static_cast<double>(cx) + 1.0 - eps;
      const double ymin = static_cast<double>(cy) + eps;
      const double ymax = static_cast<double>(cy) + 1.0 - eps;

      double t0 = 0.0;
      double t1 = 1.0;

      auto clip = [&](const double p, const double q) {
          if (std::abs(p) < eps) {
            return q >= 0.0;
          }
          const double r = q / p;
          if (p < 0.0) {
            if (r > t1) {
              return false;
            }
            if (r > t0) {
              t0 = r;
            }
          } else {
            if (r < t0) {
              return false;
            }
            if (r < t1) {
              t1 = r;
            }
          }
          return true;
        };

      if (!clip(-dx, a.x - xmin)) {
        return false;
      }
      if (!clip(dx, xmax - a.x)) {
        return false;
      }
      if (!clip(-dy, a.y - ymin)) {
        return false;
      }
      if (!clip(dy, ymax - a.y)) {
        return false;
      }
      return t0 <= t1;
    };

  int x = static_cast<int>(std::floor(a.x));
  int y = static_cast<int>(std::floor(a.y));
  const int end_x = static_cast<int>(std::floor(b.x));
  const int end_y = static_cast<int>(std::floor(b.y));

  const int step_x = (dx > 0.0) ? 1 : (dx < 0.0 ? -1 : 0);
  const int step_y = (dy > 0.0) ? 1 : (dy < 0.0 ? -1 : 0);

  const double t_delta_x = step_x == 0 ? std::numeric_limits<double>::infinity() :
    std::abs(1.0 / dx);
  const double t_delta_y = step_y == 0 ? std::numeric_limits<double>::infinity() :
    std::abs(1.0 / dy);

  const double next_bx = step_x > 0 ? std::floor(a.x) + 1.0 : std::floor(a.x);
  const double next_by = step_y > 0 ? std::floor(a.y) + 1.0 : std::floor(a.y);

  double t_max_x = step_x == 0 ? std::numeric_limits<double>::infinity() :
    std::abs((next_bx - a.x) / dx);
  double t_max_y = step_y == 0 ? std::numeric_limits<double>::infinity() :
    std::abs((next_by - a.y) / dy);

  if (intersectsInterior(x, y)) {
    return true;
  }

  int guard = map.width * map.height * 10 + 100;
  while ((x != end_x || y != end_y) && guard-- > 0) {
    if (std::abs(t_max_x - t_max_y) < 1e-15) {
      const int nx = x + step_x;
      const int ny = y + step_y;
      if (intersectsInterior(nx, y) || intersectsInterior(x, ny) ||
        intersectsInterior(nx, ny))
      {
        return true;
      }
      x = nx;
      y = ny;
      t_max_x += t_delta_x;
      t_max_y += t_delta_y;
    } else if (t_max_x < t_max_y) {
      x += step_x;
      if (intersectsInterior(x, y)) {
        return true;
      }
      t_max_x += t_delta_x;
    } else {
      y += step_y;
      if (intersectsInterior(x, y)) {
        return true;
      }
      t_max_y += t_delta_y;
    }
  }

  return false;
}

AnyAngleResult runAnyAngleSearch(
  const GridMap & map,
  const int sx,
  const int sy,
  const int gx,
  const int gy,
  const std::function<bool()> & cancel_checker)
{
  if (map.isBlocked(sx, sy) || map.isBlocked(gx, gy)) {
    return {};
  }

  const Point start{static_cast<double>(sx) + 0.5, static_cast<double>(sy) + 0.5};
  const Point goal{static_cast<double>(gx) + 0.5, static_cast<double>(gy) + 0.5};

  if (!segmentCrossesBlockedInterior(map, start, goal)) {
    return {true, {start, goal}};
  }

  const int cell_count = map.width * map.height;
  auto cell_id = [&map](const int x, const int y) {
      return y * map.width + x;
    };
  auto cell_point = [](const int x, const int y) {
      return Point{static_cast<double>(x) + 0.5, static_cast<double>(y) + 0.5};
    };

  std::vector<double> distance(
    static_cast<std::size_t>(cell_count), std::numeric_limits<double>::infinity());
  std::vector<int> parent(static_cast<std::size_t>(cell_count), -1);
  std::vector<unsigned char> closed(static_cast<std::size_t>(cell_count), 0);

  struct QueueNode
  {
    double f_cost;
    int x;
    int y;
    bool operator>(const QueueNode & other) const {return f_cost > other.f_cost;}
  };

  auto heuristic = [gx, gy](const int x, const int y) {
      return std::hypot(static_cast<double>(gx - x), static_cast<double>(gy - y));
    };

  std::priority_queue<QueueNode, std::vector<QueueNode>, std::greater<>> queue;
  const int start_id = cell_id(sx, sy);
  const int goal_id = cell_id(gx, gy);
  distance[static_cast<std::size_t>(start_id)] = 0.0;
  parent[static_cast<std::size_t>(start_id)] = start_id;
  queue.push({heuristic(sx, sy), sx, sy});

  constexpr int kNeighborCount = 8;
  const int neighbor_dx[kNeighborCount]{1, -1, 0, 0, 1, 1, -1, -1};
  const int neighbor_dy[kNeighborCount]{0, 0, 1, -1, 1, -1, 1, -1};

  while (!queue.empty()) {
    if (cancel_checker && cancel_checker()) {
      return {};
    }

    const auto current = queue.top();
    queue.pop();
    const int current_id = cell_id(current.x, current.y);
    if (closed[static_cast<std::size_t>(current_id)] != 0) {
      continue;
    }
    closed[static_cast<std::size_t>(current_id)] = 1;

    if (current_id == goal_id) {
      break;
    }

    for (int neighbor = 0; neighbor < kNeighborCount; ++neighbor) {
      const int nx = current.x + neighbor_dx[neighbor];
      const int ny = current.y + neighbor_dy[neighbor];
      if (map.isBlocked(nx, ny)) {
        continue;
      }

      const int next_id = cell_id(nx, ny);
      const int current_parent = parent[static_cast<std::size_t>(current_id)];
      int candidate_parent = current_id;
      double next_distance = distance[static_cast<std::size_t>(current_id)] +
        euclidean(cell_point(current.x, current.y), cell_point(nx, ny));

      if (current_parent >= 0) {
        const int px = current_parent % map.width;
        const int py = current_parent / map.width;
        if (!segmentCrossesBlockedInterior(map, cell_point(px, py), cell_point(nx, ny))) {
          const double parent_distance =
            distance[static_cast<std::size_t>(current_parent)] +
            euclidean(cell_point(px, py), cell_point(nx, ny));
          if (parent_distance < next_distance) {
            candidate_parent = current_parent;
            next_distance = parent_distance;
          }
        }
      }

      if (next_distance + 1e-12 < distance[static_cast<std::size_t>(next_id)]) {
        distance[static_cast<std::size_t>(next_id)] = next_distance;
        parent[static_cast<std::size_t>(next_id)] = candidate_parent;
        queue.push({next_distance + heuristic(nx, ny), nx, ny});
      }
    }
  }

  if (!std::isfinite(distance[static_cast<std::size_t>(goal_id)])) {
    return {};
  }

  std::vector<int> reversed;
  for (int index = goal_id; index != start_id; index = parent[static_cast<std::size_t>(index)]) {
    if (index < 0) {
      return {};
    }
    reversed.push_back(index);
  }
  reversed.push_back(start_id);
  std::reverse(reversed.begin(), reversed.end());

  AnyAngleResult result;
  result.found = true;
  for (const int index : reversed) {
    result.path_points.push_back(cell_point(index % map.width, index / map.width));
  }
  return result;
}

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
}  // namespace

void AnyaGlobalPlanner::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  node_ = parent.lock();
  if (!node_) {
    throw std::runtime_error("Failed to lock lifecycle node in AnyaGlobalPlanner::configure");
  }

  plugin_name_ = name;
  tf_ = tf;
  costmap_ros_ = costmap_ros;
  costmap_ = costmap_ros_->getCostmap();
  logger_ = node_->get_logger();
  clock_ = node_->get_clock();

  const std::string prefix = plugin_name_ + ".";
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "lethal_cost_threshold",
    rclcpp::ParameterValue(static_cast<int>(lethal_cost_threshold_)));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "allow_unknown", rclcpp::ParameterValue(allow_unknown_));
  nav2_util::declare_parameter_if_not_declared(
    node_, prefix + "interpolation_resolution",
    rclcpp::ParameterValue(interpolation_resolution_));

  int threshold = lethal_cost_threshold_;
  node_->get_parameter(prefix + "lethal_cost_threshold", threshold);
  node_->get_parameter(prefix + "allow_unknown", allow_unknown_);
  node_->get_parameter(prefix + "interpolation_resolution", interpolation_resolution_);
  lethal_cost_threshold_ = static_cast<unsigned char>(std::clamp(threshold, 1, 255));
  interpolation_resolution_ = std::max(0.0, interpolation_resolution_);

  RCLCPP_INFO(logger_, "Configured ANYA global planner '%s'", plugin_name_.c_str());
}

void AnyaGlobalPlanner::cleanup() {}

void AnyaGlobalPlanner::activate() {}

void AnyaGlobalPlanner::deactivate() {}

nav_msgs::msg::Path AnyaGlobalPlanner::createPlan(
  const geometry_msgs::msg::PoseStamped & start,
  const geometry_msgs::msg::PoseStamped & goal,
  std::function<bool()> cancel_checker)
{
  nav_msgs::msg::Path path;
  path.header.stamp = clock_->now();
  const std::string global_frame = costmap_ros_->getGlobalFrameID();
  path.header.frame_id = global_frame;

  auto transform_to_global = [&](const geometry_msgs::msg::PoseStamped & pose) {
      geometry_msgs::msg::PoseStamped transformed = pose;
      if (pose.header.frame_id.empty()) {
        transformed.header.frame_id = global_frame;
        return transformed;
      }
      if (pose.header.frame_id == global_frame) {
        return transformed;
      }
      return tf_->transform(pose, global_frame, tf2::durationFromSec(0.10));
    };

  geometry_msgs::msg::PoseStamped start_global;
  geometry_msgs::msg::PoseStamped goal_global;
  try {
    start_global = transform_to_global(start);
    goal_global = transform_to_global(goal);
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN(logger_, "ANYA failed to transform start or goal into '%s': %s",
      global_frame.c_str(), ex.what());
    return path;
  }

  unsigned int start_mx = 0;
  unsigned int start_my = 0;
  unsigned int goal_mx = 0;
  unsigned int goal_my = 0;
  if (!costmap_->worldToMap(
      start_global.pose.position.x, start_global.pose.position.y, start_mx, start_my) ||
    !costmap_->worldToMap(
      goal_global.pose.position.x, goal_global.pose.position.y, goal_mx, goal_my))
  {
    RCLCPP_WARN(logger_, "ANYA start or goal is outside the global costmap");
    return path;
  }

  GridMap grid;
  grid.width = static_cast<int>(costmap_->getSizeInCellsX());
  grid.height = static_cast<int>(costmap_->getSizeInCellsY());
  grid.blocked.assign(static_cast<std::size_t>(grid.width * grid.height), 0);

  {
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap_->getMutex()));
    for (int y = 0; y < grid.height; ++y) {
      for (int x = 0; x < grid.width; ++x) {
        const unsigned char cost = costmap_->getCost(
          static_cast<unsigned int>(x), static_cast<unsigned int>(y));
        const bool unknown = cost == nav2_costmap_2d::NO_INFORMATION;
        const bool lethal = cost >= lethal_cost_threshold_;
        grid.blocked[static_cast<std::size_t>(y * grid.width + x)] =
          static_cast<unsigned char>((unknown && !allow_unknown_) || lethal);
      }
    }
  }

  grid.blocked[static_cast<std::size_t>(start_my * grid.width + start_mx)] = 0;
  grid.blocked[static_cast<std::size_t>(goal_my * grid.width + goal_mx)] = 0;

  const auto result = runAnyAngleSearch(
    grid,
    static_cast<int>(start_mx),
    static_cast<int>(start_my),
    static_cast<int>(goal_mx),
    static_cast<int>(goal_my),
    cancel_checker);

  if (!result.found) {
    RCLCPP_WARN(logger_, "ANYA failed to find a global path");
    return path;
  }

  const double origin_x = costmap_->getOriginX();
  const double origin_y = costmap_->getOriginY();
  const double resolution = costmap_->getResolution();

  std::vector<Point> world_points;
  world_points.reserve(result.path_points.size());
  for (const auto & point : result.path_points) {
    world_points.push_back(
      {origin_x + point.x * resolution, origin_y + point.y * resolution});
  }

  if (!world_points.empty()) {
    world_points.front() = {start_global.pose.position.x, start_global.pose.position.y};
    world_points.back() = {goal_global.pose.position.x, goal_global.pose.position.y};
  }

  const double path_resolution = interpolation_resolution_ > 1e-6 ?
    interpolation_resolution_ : resolution;

  auto append_pose = [&](const double x, const double y, const double yaw) {
      if (!path.poses.empty()) {
        const auto & last = path.poses.back().pose.position;
        if (std::hypot(last.x - x, last.y - y) < 1e-6) {
          return;
        }
      }

      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = x;
      pose.pose.position.y = y;
      pose.pose.orientation = yawToQuaternion(yaw);
      path.poses.push_back(pose);
    };

  if (world_points.size() == 1) {
    append_pose(
      world_points.front().x, world_points.front().y,
      tf2::getYaw(goal_global.pose.orientation));
  } else {
    for (std::size_t i = 0; i + 1 < world_points.size(); ++i) {
      const auto & first = world_points[i];
      const auto & second = world_points[i + 1];
      const double dx = second.x - first.x;
      const double dy = second.y - first.y;
      const double length = std::hypot(dx, dy);
      const double yaw = length > 1e-9 ? std::atan2(dy, dx) :
        tf2::getYaw(goal_global.pose.orientation);
      const int steps = std::max(
        1, static_cast<int>(std::ceil(length / std::max(1e-6, path_resolution))));

      for (int step = 0; step <= steps; ++step) {
        if (i > 0 && step == 0) {
          continue;
        }
        const double t = static_cast<double>(step) / static_cast<double>(steps);
        append_pose(first.x + t * dx, first.y + t * dy, yaw);
      }
    }
  }

  if (!path.poses.empty()) {
    path.poses.front().pose.position = start_global.pose.position;
    path.poses.back().pose.position = goal_global.pose.position;
    path.poses.back().pose.orientation = goal_global.pose.orientation;
  }

  RCLCPP_INFO(
    logger_, "ANYA created a global path with %zu poses", path.poses.size());
  return path;
}

}  // namespace anya_global_planner

PLUGINLIB_EXPORT_CLASS(anya_global_planner::AnyaGlobalPlanner, nav2_core::GlobalPlanner)
