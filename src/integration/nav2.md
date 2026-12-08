---
order: 30
sidebar: Nav2
---
# Nav2 Integration

[Nav2](https://nav2.org/) is the standard navigation stack of ROS 2. Its BT Navigator runs behavior trees that call the planner, controller and behavior servers, and it loads *navigators* as plugins, one per navigation action. The [`auto_apms_nav2`](https://github.com/AutoAPMS/auto_apms_nav2) package provides two navigator plugins that hand the behavior tree to the AutoAPMS executor. Nav2 trees and your own behaviors then share one execution engine, one CLI and one way of registering nodes.

The servers that plan and follow paths stay untouched. Only the component that runs the behavior tree changes: instead of Nav2's own tree executor, the BT Navigator uses an AutoAPMS executor with build handlers, node manifests, executor parameters and Groot2 monitoring.

## Installation

Clone the repository into your workspace and build it:

```bash [Terminal]
cd ~/ros2_ws/src
git clone https://github.com/AutoAPMS/auto_apms_nav2.git
cd .. && rosdep install --from-paths src --ignore-src -y
colcon build --packages-up-to auto_apms_nav2 --symlink-install
```

The package supports ROS 2 Jazzy, Kilted and Lyrical. Rolling is not covered because Nav2 has no Rolling release.

## What the Package Provides

| Component | Content |
| :--- | :--- |
| `auto_apms_nav2::NavigateToPoseNavigator` | Navigator plugin that serves Nav2's `navigate_to_pose` action. Each goal runs Nav2's default tree *navigate to pose with replanning and recovery* in an AutoAPMS executor. |
| `auto_apms_nav2::GenericBehaviorNavigator` | Navigator plugin that runs any AutoAPMS behavior through the executor's `StartTreeExecutor` action. |
| Node manifest `auto_apms_nav2::behavior_tree_nodes` | All behavior tree nodes that ship with `nav2_behavior_tree` (`ComputePathToPose`, `FollowPath`, `Spin`, `Wait`, `ClearEntireCostmap`, ...). |
| Nav2 trees | Every tree that ships with `nav2_bt_navigator`, registered as a behavior with the node manifest above, e.g. `auto_apms_nav2::navigate_to_pose_w_replanning_and_recovery::MainTree`. |

The node manifest is generated when the package is built: a small tool reads the list of plugin libraries from `nav2_behavior_tree` and creates one registration adapter per library. The manifest therefore always matches the Nav2 version you build against. Nav2 describes the nodes in its documentation on [Nav2-specific behavior tree nodes](https://docs.nav2.org/rolling/getting_started/nav2_behavior_trees/nav2_specific_nodes/nav2_specific_nodes/).

### What Nav2 Nodes Expect

Nav2 nodes read a number of entries from the blackboard instead of from ports. Both navigators set them on the blackboard of the tree and of every subtree before the tree runs:

| Entry | Value |
| :--- | :--- |
| `node` | A client node for the Nav2 nodes, created by the navigator |
| `tf_buffer`, `transform_tolerance` | The BT Navigator's TF buffer and tolerance |
| `odom_smoother` | The BT Navigator's odometry smoother |
| `server_timeout`, `wait_for_service_timeout`, `cancel_timeout` | From the BT Navigator parameters `default_server_timeout`, `wait_for_service_timeout` and `default_cancel_timeout` |
| `bt_loop_duration` | The tick period of the AutoAPMS executor |
| `initial_pose_received`, `number_recoveries` | `false` and `0` |

`NavigateToPoseNavigator` also writes the pose of the action goal to the `goal` entry, which is where Nav2's trees read the target from.

### One Navigator at a Time

The navigators take part in Nav2's navigator muxer, just like Nav2's own navigators. A goal is rejected while another navigator is active, so a behavior started on the generic navigator and a `navigate_to_pose` goal never drive the robot at the same time. When the BT Navigator is deactivated, a running behavior is terminated.

## Configuration

Add the navigators to the parameters of `bt_navigator`. You can keep Nav2's own navigators for other actions, but each action name may be served by only one navigator; `auto_apms_navigate_to_pose` replaces Nav2's `navigate_to_pose` navigator.

```yaml [config/bt_navigator_params.yaml]
bt_navigator:
  ros__parameters:
    global_frame: map
    robot_base_frame: base_link
    transform_tolerance: 0.1
    navigators: ['auto_apms_navigate_to_pose', 'auto_apms_generic_behavior']
    auto_apms_navigate_to_pose:
      plugin: "auto_apms_nav2::NavigateToPoseNavigator"
    auto_apms_generic_behavior:
      plugin: "auto_apms_nav2::GenericBehaviorNavigator"
```

Each navigator creates its own executor node:

| Navigator | Executor node | Action |
| :--- | :--- | :--- |
| `NavigateToPoseNavigator` | `auto_apms_navigate_to_pose_navigator` | `navigate_to_pose` (`nav2_msgs/action/NavigateToPose`) |
| `GenericBehaviorNavigator` | `auto_apms_generic_behavior_navigator` | `/auto_apms_generic_behavior_navigator/start` (`StartTreeExecutor`) |

`NavigateToPoseNavigator` always builds Nav2's tree. For the generic navigator, the BT Navigator parameter `auto_apms_generic_behavior_navigator.default_build_handler` sets the build handler for requests that name none. The default is `auto_apms_behavior_tree::TreeFromResourceBuildHandler`, so a request can simply name a registered behavior tree.

## Usage

### Testing in Simulation

The package contains a launch file for Nav2's TurtleBot3 simulation. Install the simulation packages, for example on Jazzy:

```bash [Terminal]
sudo apt install ros-jazzy-nav2-bringup ros-jazzy-nav2-minimal-tb3-sim
```

The launch file starts `nav2_bringup`'s TurtleBot3 simulation and replaces the `bt_navigator` parameters with the configuration above. RViz opens by default; Gazebo runs without a window unless you pass `headless:=False`:

```bash [Terminal]
ros2 launch auto_apms_nav2 tb3_simulation_w_generic_bt_navigator_launch.py
```

1. **Set the initial pose.** Use *2D Pose Estimate* in RViz, or publish it. The robot starts at (-2.0, -0.5):

    ```bash [Terminal]
    ros2 topic pub -t 3 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
      "{header: {frame_id: map}, pose: {pose: {position: {x: -2.0, y: -0.5}, orientation: {w: 1.0}}}}"
    ```

    The Navigation 2 panel in RViz switches to *active* once Nav2 is ready.

2. **Send a navigation goal.** Use *Nav2 Goal* in RViz, or send it from the command line. `NavigateToPoseNavigator` serves the goal and runs Nav2's default tree in an AutoAPMS executor:

    ```bash [Terminal]
    ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
      "{pose: {header: {frame_id: map}, pose: {position: {x: 1.65, y: 0.55}, orientation: {z: 0.707, w: 0.707}}}}"
    ```

3. **Run your own behavior.** The generic navigator accepts any behavior. This one plans a path back between the pillars, follows it and looks around. Nav2 nodes accept poses as `stamp;frame;x;y;z;qx;qy;qz;qw`:

    ```bash [Terminal]
    ros2 behavior run --start-action /auto_apms_generic_behavior_navigator/start \
      --build-handler auto_apms_behavior_tree::TreeFromStringBuildHandler \
      --node-manifest auto_apms_nav2::behavior_tree_nodes \
      --build-request '
    <root BTCPP_format="4" main_tree_to_execute="GoBackAndLookAround">
      <BehaviorTree ID="GoBackAndLookAround">
        <Sequence>
          <ComputePathToPose goal="0;map;-0.55;-0.55;0;0;0;0;1" path="{path}" planner_id="GridBased"/>
          <FollowPath path="{path}" controller_id="FollowPath"/>
          <Spin spin_dist="3.14"/>
          <Wait wait_duration="1.0"/>
        </Sequence>
      </BehaviorTree>
    </root>'
    ```

The video shows steps 2 and 3 with RViz on the left, the terminal on the bottom right and, above it, what happens behind the scenes: which navigator serves the request, which node the AutoAPMS executor is ticking and which Nav2 server that node calls. Long drives play at three times the speed.

<!-- markdown-link-check-disable -->
<video class="autoapms-video" src="/videos/nav2_demo.mp4" controls muted loop playsinline preload="metadata" aria-label="Nav2 TurtleBot3 simulation: RViz, the terminal commands and a diagram of the active navigator, behavior tree node and Nav2 server. First a navigate_to_pose goal served by the AutoAPMS NavigateToPoseNavigator, then a composed behavior on the generic navigator that plans a path, follows it, spins and waits"></video>
<!-- markdown-link-check-enable -->

### Running Behaviors on the Generic Navigator

Send a behavior to the generic navigator with [`ros2 behavior run`](../reference/ros2behavior.md#ros2-behavior-run) and `--start-action`, as in the simulation above. Any tree that uses the node manifest `auto_apms_nav2::behavior_tree_nodes` can call Nav2 nodes, for example a short spin:

```bash [Terminal]
ros2 behavior run --start-action /auto_apms_generic_behavior_navigator/start \
  --build-handler auto_apms_behavior_tree::TreeFromStringBuildHandler \
  --node-manifest auto_apms_nav2::behavior_tree_nodes \
  --build-request '
<root BTCPP_format="4" main_tree_to_execute="SpinAndWait">
  <BehaviorTree ID="SpinAndWait">
    <Sequence>
      <Spin spin_dist="1.57"/>
      <Wait wait_duration="1.0"/>
    </Sequence>
  </BehaviorTree>
</root>'
```

`ros2 behavior list | grep auto_apms_nav2` shows the Nav2 trees that are available as behaviors.

### Mixing Nav2 Nodes With Your Own

The real benefit shows when a behavior combines Nav2 with the rest of your system. Register your trees with the Nav2 node manifest and your own manifest side by side:

```cmake [CMakeLists.txt]
find_package(auto_apms_behavior_tree REQUIRED)

auto_apms_behavior_tree_register_trees(
  behavior/inspect_station.xml
  NODE_MANIFEST
  auto_apms_nav2::behavior_tree_nodes
  config/node_manifest.yaml
)
```

The tree can then use Nav2 nodes, nodes of other integrations and your own nodes, for example a `RosServiceNode` that triggers a camera:

```xml [behavior/inspect_station.xml]
<BehaviorTree ID="InspectStation">
  <Sequence>
    <ComputePathToPose goal="{station_pose}" path="{path}" planner_id="GridBased"/>
    <FollowPath path="{path}" controller_id="FollowPath"/>
    <TakeInspectionImage/>
    <Spin spin_dist="3.14"/>
    <TakeInspectionImage/>
  </Sequence>
</BehaviorTree>
```

`TakeInspectionImage` stands for one of your own nodes, and so does whatever writes `station_pose` to the blackboard, for example a node that looks up the station in your map database. Start the behavior on the generic navigator:

```bash [Terminal]
ros2 behavior run my_package::inspect_station::InspectStation \
  --start-action /auto_apms_generic_behavior_navigator/start
```

Because the tree is a regular AutoAPMS behavior, it can also be [nested in other behaviors](../tutorial/building-behavior-trees.md), used in a [mission](../concept/mission-architecture.md) or edited in AutoAPMS Studio.
