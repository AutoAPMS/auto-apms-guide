---
order: 10
sidebar: PX4 Autopilot
---
# PX4 Autopilot Integration

The [`auto-apms-px4`](https://github.com/AutoAPMS/auto-apms-px4) repository connects AutoAPMS with [PX4 Autopilot](https://px4.io/). It lets a companion computer orchestrate a PX4 vehicle from behavior trees and turns behaviors into regular PX4 flight modes. Everything builds on the [PX4 ROS 2 Control Interface](https://docs.px4.io/main/en/ros2/px4_ros2_control_interface.html) (`px4_ros2_cpp`) and the standard `px4_msgs` topics, so no PX4 firmware changes are required.

The integration follows one rule: **PX4 always has the last word.** A behavior never writes setpoints behind the autopilot's back. It either requests one of PX4's own modes or it runs inside a mode that PX4 registered, activated and can take away again. Failsafes, RC override and the ground control station (GCS) keep working exactly as they do without AutoAPMS.

## Installation

The repository follows the branch naming of the PX4 ecosystem (`release/1.17`, ...). Check out the branch that matches your PX4 firmware, and use the same branch for [`px4_msgs`](https://github.com/PX4/px4_msgs) and [`px4-ros2-interface-lib`](https://github.com/Auterion/px4-ros2-interface-lib). The repository pins these dependencies in `dependencies.repos`, which you can import into your workspace:

```bash [Terminal]
cd ~/ros2_ws/src
git clone -b release/1.17 https://github.com/AutoAPMS/auto-apms-px4.git
vcs import < auto-apms-px4/dependencies.repos
cd .. && colcon build --packages-up-to auto_apms_px4 --symlink-install
```

The integration supports ROS 2 Jazzy, the distribution supported upstream by PX4 (Kilted is end-of-life).

The flight controller (FMU) must be connected to ROS 2 as described in the [PX4 ROS 2 user guide](https://docs.px4.io/main/en/ros2/user_guide.html), for example through the uXRCE-DDS agent. The same setup works with PX4 SITL.

The repository contains two packages:

| Package | Content |
| :--- | :--- |
| `auto_apms_px4` | Behavior tree nodes, reusable behavior trees, skills, helpers for custom modes and the behavior mode executor. |
| `auto_apms_px4_interfaces` | ROS 2 actions used by the skills (`Takeoff`, `GoTo`, `Land`, `RTL`, ...) and the `RegisteredMode` message. |

## Four Ways to Drive PX4

The integration offers four building blocks. They can be combined freely within one behavior tree.

| Building block | What it does | Extra processes | Use it when |
| :--- | :--- | :---: | :--- |
| [Vehicle command nodes](#vehicle-command-nodes) | Send `VehicleCommand` messages straight to the FMU and observe its state | None | PX4's built-in modes (takeoff, hold, land, RTL, mission, ...) cover what you need |
| [Skills](#skills) | ROS 2 action servers that run a PX4 mode per goal and report feedback and a result | Skill container | You need goal, feedback and result semantics, e.g. to go to a position and know when it is reached |
| [Custom modes](#custom-modes) | Your own `px4_ros2` modes, registered with PX4 at runtime | Your mode node | You implement your own guidance or control and want PX4 to treat it like any other mode |
| [Behavior mode executor](#behavior-mode-executor) | A PX4 mode that runs an AutoAPMS behavior when selected | Executor node | The pilot or the GCS should start the automation, e.g. from an RC switch |

### Vehicle Command Nodes

These nodes talk to the FMU directly. You only need the behavior tree executor; no additional node has to run on the companion computer.

The central node is [`SendVehicleCommand`](../reference/behavior-tree-nodes.md#sendvehiclecommand). It publishes any `VehicleCommand` and waits for PX4's acknowledgement. Other nodes switch and check flight modes, check the arming state or read the position. The [node reference](../reference/behavior-tree-nodes.md#overview-auto-apms-px4) lists all of them with their ports.

Because every command waits for its acknowledgement, a command that PX4 silently rejects makes the node fail instead of leaving the tree waiting forever.

The package registers a set of reusable trees built from these nodes under the resource `auto_apms_px4::vehicle_command`. They follow a simple naming convention: `Set*` trees request a state and return once PX4 reflects it, `Do*` trees perform a maneuver and return once PX4 reports that it completed.

| Tree | Effect |
| :--- | :--- |
| `SetArm`, `SetDisarm` | Arm or disarm and wait for the arming state. |
| `SetModeHold`, `SetModeRTL`, `SetModeLand`, `SetModeTakeoff`, `SetModePosition`, `SetModeMission` | Switch to the mode and wait until it is active. |
| `SwitchModeAndWait` | Switch to the mode given by the `nav_state` port and wait until it is active. |
| `SwitchToNamedModeAndWait` | Same, but resolve the mode by name first. Use this for custom modes. |
| `SetGlobalGoTo` | Reposition to `lat`, `lon`, `alt` (and optionally `yaw`) without waiting for arrival. |
| `SetPx4Param` | Set a PX4 parameter by its index (blackboard parameters `bb.param_number` and `bb.param_value`). |
| `DoTakeoff`, `DoLanding` | Take off or land and wait until PX4 reports completion. |

You can reuse these trees in your own behaviors with the [`<include>` element](../tutorial/building-behavior-trees.md#including-other-behavior-trees). The include picks only the named tree and the trees it depends on:

::: code-group

```xml [behavior/takeoff_and_land.xml]
<root BTCPP_format="4" main_tree_to_execute="TakeoffAndLand">
  <include autoapms="auto_apms_px4::vehicle_command::SetArm"/>
  <include autoapms="auto_apms_px4::vehicle_command::DoTakeoff"/>
  <include autoapms="auto_apms_px4::vehicle_command::DoLanding"/>

  <BehaviorTree ID="TakeoffAndLand">
    <Sequence>
      <SubTree ID="SetArm"/>
      <SubTree ID="DoTakeoff"/>
      <SubTree ID="DoLanding"/>
    </Sequence>
  </BehaviorTree>
</root>
```

```cmake [CMakeLists.txt]
auto_apms_behavior_tree_register_trees(
  "behavior/takeoff_and_land.xml"
  NODE_MANIFEST
  "auto_apms_behavior_tree::behavior_tree_nodes"
  "auto_apms_px4::behavior_tree_nodes"
)
```

```bash [Terminal]
ros2 behavior run my_package::takeoff_and_land::TakeoffAndLand
```

:::

`auto_apms_px4` itself registers a very similar tree as `auto_apms_px4::example::TakeoffAndLand`, which you can run right away against a simulated vehicle. The same resource also contains `Reposition`, which flies to a local position with vehicle commands only (see [Testing in Simulation](#testing-in-simulation)).

### Skills

Skills wrap PX4 modes as ROS 2 action servers. When a skill receives a goal, it activates its mode, publishes feedback while the mode runs and returns a result once the mode completes or fails. Start all skills in one component container:

```bash [Terminal]
ros2 launch auto_apms_px4 skills_launch.py namespace:=my_vehicle
```

| Action name | Interface | Effect |
| :--- | :--- | :--- |
| `arm_disarm` | `auto_apms_px4_interfaces/action/ArmDisarm` | Arm or disarm, optionally waiting until the vehicle is ready to arm |
| `takeoff` | `auto_apms_px4_interfaces/action/Takeoff` | Take off to an altitude |
| `go_to_global`, `go_to_local` | `auto_apms_px4_interfaces/action/GoTo` | Fly to a global or local position with velocity limits and arrival thresholds |
| `enable_hold` | `auto_apms_px4_interfaces/action/EnableHold` | Hold the current position |
| `land` | `auto_apms_px4_interfaces/action/Land` | Land at the current position |
| `rtl` | `auto_apms_px4_interfaces/action/RTL` | Return to launch |
| `set_actuators` | `auto_apms_px4_interfaces/action/SetActuators` | Command motors and servos directly |

The behavior tree nodes `GoTo`, `GoToLocal`, `GoToGlobal` and `SetActuators` are the matching clients. `GoTo` selects the action server through its `frame` port, so the same node serves both `go_to_local` and `go_to_global`. The tree `auto_apms_px4::relative_goto::RelativeGoTo` shows how to combine `GetLocalPosition` with `GoTo` to fly relative to the current position.

Since every skill is an ordinary ROS 2 action, you can also call it from C++ or Python code that does not use behavior trees at all. `auto_apms_px4` ships a small example (`takeoff_and_land_example`) that does exactly that.

### Custom Modes

If PX4's built-in modes are not enough, you write your own mode as a subclass of `px4_ros2::ModeBase` and let `auto_apms_px4` handle the registration. The helpers wait for the FMU, register the mode and announce its dynamically assigned `nav_state` on the `registered_modes` topic, so behaviors can find the mode by name:

| Helper | Your mode derives from | The mode is activated by |
| :--- | :--- | :--- |
| `ModeRegistrationFactory<ModeT>` | `px4_ros2::ModeBase` | Switching to its `nav_state` (from a behavior tree, an RC switch or the GCS) |
| `ModeProxyActionFactory<ActionT, ModeT>` | `auto_apms_px4::ActionDrivenMode<ActionT>` | Sending a goal to the action server the factory creates, i.e. the mode becomes a [skill](#skills) |

A plain mode looks like this:

```cpp [my_mode.cpp]
#include "auto_apms_px4/mode_registration.hpp"
#include "px4_ros2/components/mode.hpp"

namespace my_pkg
{

class MyMode : public px4_ros2::ModeBase
{
public:
  MyMode(rclcpp::Node & node, const px4_ros2::ModeBase::Settings & settings) : px4_ros2::ModeBase(node, settings)
  {
    // Create your px4_ros2 setpoint types here
  }

  void onActivate() override {}
  void onDeactivate() override {}
  void updateSetpoint(float dt_s) override { /* Publish your setpoints */ }
};

class MyModeComponent : public auto_apms_px4::ModeRegistrationFactory<MyMode>
{
public:
  explicit MyModeComponent(const rclcpp::NodeOptions & options) : ModeRegistrationFactory("My Mode", options) {}
};

}  // namespace my_pkg

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(my_pkg::MyModeComponent)
```

Once the node runs, the mode shows up in the GCS like any other mode, and a behavior tree switches to it by name:

```xml
<include autoapms="auto_apms_px4::vehicle_command::SwitchToNamedModeAndWait"/>
<!-- ... -->
<SubTree ID="SwitchToNamedModeAndWait" mode_name="My Mode"/>
```

An action-driven mode turns your own guidance into a [skill](#skills). Define a ROS 2 action for goal, feedback and result, derive the mode from `auto_apms_px4::ActionDrivenMode<ActionT>` and pair it with an action server using `ModeProxyActionFactory`. The mode is then activated by sending a goal, for example from a `RosActionNode` in a behavior tree:

```cpp [my_skill.cpp]
#include "auto_apms_px4/mode.hpp"
#include "auto_apms_px4/mode_proxy_action.hpp"
#include "my_pkg_interfaces/action/my_skill.hpp"

namespace my_pkg
{

using MySkillAction = my_pkg_interfaces::action::MySkill;

class MySkillMode : public auto_apms_px4::ActionDrivenMode<MySkillAction>
{
public:
  MySkillMode(
    rclcpp::Node & node, px4_ros2::ModeBase::Settings settings,
    std::shared_ptr<ActionContextType> action_context_ptr)
  : ActionDrivenMode{node, settings, action_context_ptr}
  {
    // Create your px4_ros2 setpoint types here
  }

private:
  void updateSetpointWithGoal(
    float dt_s, std::shared_ptr<const Goal> goal_ptr, std::shared_ptr<Feedback> feedback_ptr,
    std::shared_ptr<Result> result_ptr) final
  {
    // Drive the vehicle towards the goal, then call completed(px4_ros2::Result::Success)
  }
};

class MySkill : public auto_apms_px4::ModeProxyActionFactory<MySkillAction, MySkillMode>
{
public:
  explicit MySkill(const rclcpp::NodeOptions & options) : ModeProxyActionFactory{"my_skill", options} {}
};

}  // namespace my_pkg

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(my_pkg::MySkill)
```

`ActionDrivenMode` offers hooks that receive the goal, such as `onActivateWithGoal` and `updateSetpointWithGoal`. The skill sources in `auto_apms_px4/src/skill/` are complete examples of this pattern. Both factories build on `ModeRegistrationHandler` (wait for the FMU, register, announce), which you can also use directly if you want to manage the lifetime of the mode yourself.

### Behavior Mode Executor

The behavior mode executor turns an AutoAPMS behavior into a PX4 mode. It registers a mode (named `AutoAPMS Behavior` by default) with PX4. When this mode is selected, PX4 puts the executor in charge and the executor runs the behavior. This way the automation is started from PX4 itself: by an RC switch, from the GCS, or immediately after startup.

```bash [Terminal]
ros2 launch auto_apms_px4 behavior_mode_executor_launch.py \
  behavior:=auto_apms_px4::example::TakeoffAndLand
```

The executor builds the behavior tree ahead of time, so activating the mode only starts ticking an existing tree. A pilot override or a failsafe deactivates the mode and terminates the behavior. When the behavior ends, the executor performs a configurable reaction and builds a fresh tree for the next activation.

| Parameter | Default | Changeable at runtime | Description |
| :--- | :---: | :---: | :--- |
| `activation` | `armed` | No | When PX4 may activate the executor: `armed`, `always` or `immediately`. |
| `mode_name` | `AutoAPMS Behavior` | No | Name of the mode as shown in the GCS. |
| `on_completion` | `hold` | Yes | Reaction after the behavior succeeds: `hold`, `rtl`, `land`, `disarm`, `complete` (hand control back to PX4) or `none`. |
| `on_failure` | `hold` | Yes | Reaction after the behavior fails (same options). |
| `defer_failsafes` | `false` | Yes | Defer PX4 failsafes while the behavior runs. Use with care. |
| `preload_behaviors` | | No | [Behaviors to add to the library](../concept/behavior-executor.md#preloading-the-library) at startup, at least one. The mode initially runs the last one. The launch file sets this parameter from its argument `behavior`. |

Changes to the dynamic parameters take effect the next time the executor is put in charge.

#### Changing the Behavior

The mode runs the behavior that was set last in the executor's [behavior library](../concept/behavior-executor.md#setbehavior). Two interfaces change it. Both first build the new behavior tree and only accept it if that succeeds, so a broken behavior never replaces a working one:

```bash [Terminal]
# Set the behavior without running it
ros2 behavior set /behavior_mode_executor/set_behavior my_package::takeoff_and_land::TakeoffAndLand

# Set the behavior and start it: the executor requests its mode and waits until PX4 activates it
ros2 behavior run my_package::takeoff_and_land::TakeoffAndLand --executor /behavior_mode_executor

# Run a tree of the library once. The mode still runs the behavior that was set last afterwards
ros2 behavior run --executor /behavior_mode_executor --build-handler library --entry-point TakeoffAndLand
```

The `start` action (`auto_apms_interfaces/action/StartTreeExecutor`) can also be called without the `ros2 behavior` CLI. With `attach: true` (the default) the goal stays open until the behavior ends and returns its result. A detached goal succeeds as soon as PX4 has activated the mode:

```bash [Terminal]
ros2 action send_goal /behavior_mode_executor/start auto_apms_interfaces/action/StartTreeExecutor \
  "{build_request: 'my_package::takeoff_and_land::TakeoffAndLand', attach: true}" --feedback
```

Both interfaces reject requests while the executor is in charge. They accept an optional `build_handler`: a different build handler is used for this behavior only and requires the executor parameter `allow_other_build_handlers`. The executor's own build handler changes only with its `build_handler` parameter.

::: warning Keep the build short
The executor can't answer PX4 while it verifies and builds a behavior. If this takes longer than about a second, PX4 removes the mode and the executor exits. The time grows with the size of the library and depends on the companion computer, so measure it there.
:::

Unlike a custom mode, the executor's mode is not announced on `registered_modes`, so another behavior tree cannot switch to it by name. The executor is meant for automation that PX4 starts, not for automation that a behavior starts.

While the executor is in charge, the vehicle command nodes send their commands on PX4's mode executor command topic and on behalf of the executor. PX4 therefore attributes a mode switch requested by the behavior to the executor itself, and the executor stays in charge.

::: warning Skills end the behavior
PX4 takes every command of a [skill](#skills) for one of the pilot. As soon as a behavior uses a skill (`GoTo`, `GoToLocal`, `GoToGlobal`, `SetActuators` or your own), the executor is no longer in charge and the behavior ends. Use the vehicle command nodes in behaviors for the executor, and skills in behaviors that you run standalone.
:::

::: tip Built on a generic executor
The behavior mode executor is not a special case of AutoAPMS. It embeds the regular [`GenericTreeExecutorNode`](../concept/behavior-executor.md#executor-classes) inside a `px4_ros2::ModeExecutorBase` and adds its own parameters to the same ROS 2 node. If you need an executor that is triggered by something other than PX4, the same pattern applies.
:::

#### Deriving Your Own Mode Executor

To add something that is specific to your system, derive from `BehaviorModeExecutor` and host it with a node derived from `BehaviorModeExecutorNode`. Parameters, services and actions stay the same:

```cpp
#include "auto_apms_px4/behavior_mode_executor.hpp"

namespace my_pkg
{

class MyModeExecutor : public auto_apms_px4::BehaviorModeExecutor
{
public:
  using auto_apms_px4::BehaviorModeExecutor::BehaviorModeExecutor;

  void onActivate() override
  {
    // Your own code, e.g. switch on a payload
    auto_apms_px4::BehaviorModeExecutor::onActivate();
  }
};

class MyModeExecutorNode : public auto_apms_px4::BehaviorModeExecutorNode
{
public:
  explicit MyModeExecutorNode(const rclcpp::NodeOptions & options)
  : BehaviorModeExecutorNode(options, makeFactory<MyModeExecutor>())
  {
  }
};

}  // namespace my_pkg

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(my_pkg::MyModeExecutorNode)
```

Link your library against `auto_apms_px4::auto_apms_px4_behavior_mode_executor`.

## Example: Inspection Flight With a Safe Fallback

The following behavior takes off, flies a square at 10 m altitude using the `GoToLocal` skill and lands. If any step fails, the vehicle returns to launch. The skills must be running.

```xml [behavior/square.xml]
<root BTCPP_format="4" main_tree_to_execute="FlySquare">
  <include autoapms="auto_apms_px4::vehicle_command::SetArm"/>
  <include autoapms="auto_apms_px4::vehicle_command::DoTakeoff"/>
  <include autoapms="auto_apms_px4::vehicle_command::DoLanding"/>
  <include autoapms="auto_apms_px4::vehicle_command::SetModeRTL"/>

  <BehaviorTree ID="FlySquare">
    <Fallback>
      <Sequence>
        <SubTree ID="SetArm"/>
        <SubTree ID="DoTakeoff"/>
        <GoToLocal vector="10;0;-10"/>
        <GoToLocal vector="10;10;-10"/>
        <GoToLocal vector="0;10;-10"/>
        <GoToLocal vector="0;0;-10"/>
        <SubTree ID="DoLanding"/>
      </Sequence>
      <SubTree ID="SetModeRTL"/>
    </Fallback>
  </BehaviorTree>
</root>
```

Run it standalone with `ros2 behavior run`. The behavior mode executor can't run it because of [the skills](#behavior-mode-executor). To let the pilot start such a flight with an RC switch, replace `GoToLocal` with vehicle command nodes.

### Testing in Simulation

A version of this flight runs in PX4 SITL with Gazebo. Start the simulated x500 quadcopter from your PX4-Autopilot checkout and the uXRCE-DDS agent in a second terminal:

```bash [Terminal]
make px4_sitl gz_x500
```

```bash [Terminal]
MicroXRCEAgent udp4 -p 8888
```

PX4 refuses to arm without a link to a ground control station, so keep QGroundControl open while you test.

::: tip Arming without a ground control station
The check comes from the GCS connection loss failsafe. PX4 requires the link only while [`NAV_DLL_ACT`](https://docs.px4.io/main/en/advanced_config/parameter_reference.html#NAV_DLL_ACT) is greater than 0, and the `gz_x500` airframe sets it to 2 (Return). To test without QGroundControl, disable the failsafe in the PX4 shell (`pxh>`):

```bash [Terminal]
param set NAV_DLL_ACT 0
```

Do this in simulation only. On a real vehicle the failsafe protects you when the link is lost.
:::

1. **Start the skills.** The skill container registers `go_to_local` and the other skill modes with PX4:

    ```bash [Terminal]
    ros2 launch auto_apms_px4 skills_launch.py
    ```

2. **Fly with the skills.** This tree arms, takes off to PX4's default takeoff altitude, flies to two waypoints at 3 m altitude with `GoToLocal` and lands. `SetArm`, `DoTakeoff` and `DoLanding` are [included](../tutorial/building-behavior-trees.md#including-other-behavior-trees) from `auto_apms_px4::vehicle_command` by their resource identity:

    ```bash [Terminal]
    ros2 behavior run --build-handler auto_apms_behavior_tree::TreeFromStringBuildHandler \
      --node-manifest auto_apms_px4::behavior_tree_nodes \
      --build-request '
    <root BTCPP_format="4" main_tree_to_execute="FlyWithSkills">
      <include autoapms="auto_apms_px4::vehicle_command::SetArm"/>
      <include autoapms="auto_apms_px4::vehicle_command::DoTakeoff"/>
      <include autoapms="auto_apms_px4::vehicle_command::DoLanding"/>
      <BehaviorTree ID="FlyWithSkills">
        <Sequence>
          <SubTree ID="SetArm"/>
          <SubTree ID="DoTakeoff"/>
          <GoToLocal vector="0;6;-3" max_horizontal_vel="3"/>
          <GoToLocal vector="6;6;-3" max_horizontal_vel="3"/>
          <SubTree ID="DoLanding"/>
        </Sequence>
      </BehaviorTree>
    </root>'
    ```

3. **Fly with vehicle commands only.** The same kind of flight works without the skills. This tree completes the square and returns to the start with the reposition command, and PX4 flies to each waypoint in its own Hold mode. The waypoint logic lives in the tree `Reposition`, which `auto_apms_px4` registers under `auto_apms_px4::example`, so the behavior includes it by its resource identity like the vehicle command trees:

    ```bash [Terminal]
    ros2 behavior run --build-handler auto_apms_behavior_tree::TreeFromStringBuildHandler \
      --node-manifest auto_apms_px4::behavior_tree_nodes \
      --build-request '
    <root BTCPP_format="4" main_tree_to_execute="FlyWithCommands">
      <include autoapms="auto_apms_px4::vehicle_command::SetArm"/>
      <include autoapms="auto_apms_px4::vehicle_command::DoTakeoff"/>
      <include autoapms="auto_apms_px4::vehicle_command::DoLanding"/>
      <include autoapms="auto_apms_px4::example::Reposition"/>
      <BehaviorTree ID="FlyWithCommands">
        <Sequence>
          <SubTree ID="SetArm"/>
          <SubTree ID="DoTakeoff"/>
          <Script code="x := 6; y := 0; z := -3"/>
          <SubTree ID="Reposition" _autoremap="true"/>
          <Script code="x := 0; y := 0; z := -3"/>
          <SubTree ID="Reposition" _autoremap="true"/>
          <SubTree ID="DoLanding"/>
        </Sequence>
      </BehaviorTree>
    </root>'
    ```

Add `--state-change-logger` to `ros2 behavior run` to print every node transition of a tree.

`Reposition` reads the target from the blackboard entries `x`, `y` and `z` (north, east, down in meters, like the `vector` of `GoToLocal`). `_autoremap="true"` shares them with the subtree. `SendCmdDoReposition` expects a global WGS84 position, so the subtree offsets the current global position by the difference between target and current local position with `OffsetGlobalPosition`. The reposition command does not wait for arrival, so the subtree then polls the local position until the vehicle is within 0.5 m. The `Sleep` in that loop returns `RUNNING`, which lets the executor process new position messages between checks:

```xml [auto_apms_px4/behavior/example.xml]
<BehaviorTree ID="Reposition">
  <Sequence>
    <GetLocalPosition north="{pos_n}" east="{pos_e}" down="{pos_d}"/>
    <GetGlobalPosition lat="{lat}" lon="{lon}" alt="{alt}"/>
    <Script code="dn := x - pos_n; de := y - pos_e; dd := z - pos_d"/>
    <OffsetGlobalPosition lat="{lat}" lon="{lon}" alt="{alt}" north="{dn}" east="{de}" down="{dd}"
                          target_lat="{target_lat}" target_lon="{target_lon}" target_alt="{target_alt}"/>
    <SendCmdDoReposition latitude="{target_lat}" longitude="{target_lon}" altitude="{target_alt}" ground_speed="3"/>
    <RetryUntilSuccessful num_attempts="-1">
      <Sequence>
        <Sleep msec="200"/>
        <GetLocalPosition north="{pos_n}" east="{pos_e}" down="{pos_d}"/>
        <ScriptCondition code="(pos_n - x) * (pos_n - x) + (pos_e - y) * (pos_e - y) &lt; 0.25"/>
      </Sequence>
    </RetryUntilSuccessful>
  </Sequence>
</BehaviorTree>
```

The skill version is shorter because `GoToLocal` takes local coordinates and finishes only when the goal is reached. The vehicle command version needs no extra process and keeps the vehicle in one of PX4's built-in modes throughout.

The video shows steps 2 and 3 with Gazebo on the left, the terminal on the bottom right and, above it, what happens behind the scenes: which part of the tree is active, whether it talks to PX4 through vehicle commands or through the `go_to_local` skill, and the arming state, mode and altitude that PX4 reports. Takeoff and landing play at twice the speed, the waypoints at three times the speed.

<!-- markdown-link-check-disable -->
<video class="autoapms-video" src="/videos/px4_demo.mp4" controls muted loop playsinline preload="metadata" aria-label="PX4 SITL with Gazebo: an x500 quadcopter, the terminal commands and a diagram of the active behavior tree node, the vehicle command topic, the go_to_local skill and the live PX4 arming state, mode and altitude. A first tree flies two waypoints with the GoToLocal skill and lands; a second tree flies back with the included Reposition tree and vehicle commands only"></video>
<!-- markdown-link-check-enable -->

## Behavior Tree Nodes

The node manifest `auto_apms_px4::behavior_tree_nodes` registers all nodes of this integration. Pass it to `auto_apms_behavior_tree_register_trees` as shown above, or derive your own registrations from it using the [`parent` field](../concept/common-resources.md#behavior-tree-node-manifests). The [node reference](../reference/behavior-tree-nodes.md#overview-auto-apms-px4) lists all ports.
