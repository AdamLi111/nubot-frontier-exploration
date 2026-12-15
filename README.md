# ME495 Homework 4: Nubot Navigation

Author: <Your Name>

The `nubot_nav` package maps the `nubot` Gazebo world with Nav2 and `slam_toolbox`, either
by clicking goals in rviz or autonomously with frontier exploration.

## Usage

Manual exploration (set goals with **Nav2 Goal** in rviz):
```
ros2 launch nubot_nav manual_explore.launch.xml
```

Autonomous exploration:
```
ros2 launch nubot_nav explore.launch.xml
```

Both launch files take `world:=nubot_simple.sdf` (default) or `world:=nubot_world.sdf`.

Save the map from the repository root once exploration finishes (the node logs
`No reachable frontiers`):
```
ros2 run nav2_map_server map_saver_cli -f maps/nubot_simple
```

## Configuration

- `config/nav2_params.yaml`: Nav2 parameters. The footprint is a circle of radius 1.3 m that
  covers the whole robot.
- `explore` node parameters:
  - `frequency` (default 1.0 Hz): how often frontiers are recomputed
  - `min_frontier_size` (default 1.0 m): shorter frontiers are ignored
  - `max_goal_cost` (default 50): highest global costmap cost (0 to 100) allowed at a goal
  - `visited_radius` (default 1.0 m): frontiers this close to an earlier goal are skipped

## Exploration Algorithm: Frontier Exploration

Based on Yamauchi's frontier-based exploration:
1. Find frontier cells in `/map`: free cells next to unknown cells.
2. Group touching frontier cells into frontiers and drop the short ones.
3. On each frontier, pick the cell closest to its center where the robot fits in the
   global costmap.
4. Send the nearest of these goals to Nav2, and repeat when it finishes. Each goal is tried
   once, so unreachable frontiers are skipped.

Frontiers are shown in rviz as green points on the `frontiers` topic.

## Videos

Previews at 8× speed; click one for the full recording (WebM).

### Manual Exploration
[![Manual exploration in rviz, 8x speed](media/manual_exploration.webp)](media/manual_exploration.webm)

### Frontier Exploration
[![Frontier exploration in rviz, 8x speed](media/frontier_exploration.webp)](media/frontier_exploration.webm)
