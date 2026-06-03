# ROS2 Local Planner: MPPI Controller

ROS2/Nav2 package for a course project on mobile robot path planning.
The package provides:

- `mppi_controller::MPPIController` - custom local controller plugin for Nav2.
- `anya_global_planner::AnyaGlobalPlanner` - global planner plugin used by the
  integrated demo launch file.
- `mppi_visual_demo` - standalone RViz demo for visualizing MPPI rollouts.

Связанный репозиторий с CLI-бенчмарками и графиками глобального планировщика:
`https://github.com/dumon4uk/ROS2_global_planner`.

## Требования

- ROS2 Kilted
- Nav2
- `colcon`
- C++17 compiler

## Сборка

Из корня рабочей области, где находится пакет:

```bash
colcon build --packages-select mppi_controller
source install/setup.bash
```

Если пакет клонирован как отдельный репозиторий, команда выглядит так:

```bash
cd ROS2_local_planner
source /opt/ros/kilted/setup.bash
colcon build --packages-select mppi_controller
source install/setup.bash
```

## Nav2 launch

Пакет содержит launch-файл, который подключает кастомные плагины к стандартному
Nav2 bringup:

```bash
ros2 launch mppi_controller anya_mppi_nav2.launch.py \
  map:=/path/to/map.yaml \
  use_sim_time:=false
```

Для запуска в симуляции укажите `use_sim_time:=true` и используйте карту,
совместимую с выбранной средой:

```bash
ros2 launch mppi_controller anya_mppi_nav2.launch.py \
  map:=/path/to/map.yaml \
  use_sim_time:=true
```

После запуска задайте начальную позу робота в RViz через `2D Pose Estimate`, а
затем отправьте цель через `Nav2 Goal`.

## Конфигурация Nav2

Основной файл параметров:

```text
config/nav2_mppi_params.yaml
```

Ключевые plugin entries:

```yaml
planner_server:
  ros__parameters:
    planner_plugins: ["GridBased"]
    GridBased:
      plugin: "anya_global_planner::AnyaGlobalPlanner"
      lethal_cost_threshold: 253
      allow_unknown: false
      interpolation_resolution: 0.10

controller_server:
  ros__parameters:
    controller_plugins: ["FollowPath"]
    FollowPath:
      plugin: "mppi_controller::MPPIController"
      use_stabilized_command: true
```

`interpolation_resolution` уплотняет sparse any-angle путь перед передачей в
локальный контроллер. Это помогает MPPI отслеживать путь, заданный дискретным
набором поз.

`use_stabilized_command` оставляет активным кастомный controller plugin, но
использует bounded lookahead-команду для устойчивого движения. Для эксперимента
с raw MPPI sampler можно поставить `false`.

## Standalone MPPI visualization

Для быстрой проверки без полного Nav2 stack:

```bash
ros2 launch mppi_controller mppi_visual_demo.launch.py
```

Демо публикует:

- `/mppi_demo/global_path`
- `/mppi_demo/best_trajectory`
- `/mppi_demo/markers`
- `/odom`

RViz-конфиг берется из `config/mppi_demo.rviz`.

## Полезные проверки

```bash
ros2 lifecycle nodes
ros2 param get /planner_server GridBased.plugin
ros2 param get /controller_server FollowPath.plugin
ros2 topic echo /plan
ros2 topic echo /cmd_vel
```

Для записи эксперимента:

```bash
ros2 bag record /tf /tf_static /map /scan /odom /cmd_vel /plan \
  /local_costmap/costmap /global_costmap/costmap
```

## Связанные эксперименты

Скрипты для сравнения ANYA/Navfn и custom MPPI/DWB находятся в соседнем
репозитории `ROS2_global_planner`. После сборки этого пакета они могут запускать
данный controller plugin через `install/setup.bash`.
