---
order: 40
sidebar: Simulation Sandbox
---
# Simulation Sandbox

Not every idea needs a robot, a physics engine or a full navigation stack. The [`auto_apms_simulation`](https://github.com/AutoAPMS/auto_apms_simulation) package is a lightweight sandbox for prototyping behaviors and for experimenting with reasoning: it wraps [PyRoboSim](https://github.com/sea-bass/pyrobosim), a 2D simulator for mobile robots that navigate between rooms, pick up objects and place them somewhere else. A world starts in seconds, runs on any laptop and shows in a small window what each robot does.

Use it to try out how a behavior tree decides, how several robots react to each other, or how the [mission architecture](../concept/mission-architecture.md) switches to a contingency, before you move the same logic to a real platform with [PX4](./px4.md), [ros2_control](./ros2-control.md) or [Nav2](./nav2.md).

<!-- markdown-link-check-disable -->
<video class="autoapms-video" src="https://github.com/user-attachments/assets/c7a63a50-b064-4db2-97ab-4d81464374d6" controls muted loop playsinline preload="metadata" aria-label="PyRoboSim sandbox: robots cross a hall and retreat when the hallway ahead is occupied"></video>
<!-- markdown-link-check-enable -->

## Installation

Clone the repository into your workspace next to AutoAPMS. PyRoboSim itself is fetched and built with the package, but its Python dependencies must be installed with `pip`:

```bash [Terminal]
cd ~/ros2_ws/src
git clone https://github.com/AutoAPMS/auto_apms_simulation.git
cd .. && rosdep install --from-paths src --ignore-src -y
python3 -m pip install -r src/auto_apms_simulation/requirements.txt --break-system-packages
colcon build --packages-up-to auto_apms_simulation --symlink-install
```

::: tip
If you'd rather keep your system Python clean, install the requirements into a virtual environment created with `python3 -m venv --system-site-packages` and add its `site-packages` folder to `PYTHONPATH` before you launch the sandbox.
:::

## Behavior Tree Nodes

The nodes talk to the ROS 2 interface of PyRoboSim and are registered by the node manifest `auto_apms_simulation::behavior_tree_nodes`.

| Node | Purpose |
| :--- | :--- |
| `NavigateToLocation` | Plan a path for a robot and drive it to a room, a hallway or another location. |
| `PickObject`, `PlaceObject` | Pick up an object by name (or the nearest one), or place the object the robot holds. |
| `GetRobotState` | Write the battery level and the last visited location of a robot to the blackboard. |
| `IsLocationOccupied` | Succeed if a robot (filtered by a regular expression) is at a given location. |
| `RobotSharesCurrentLocation` | Succeed if another robot is at the same location as the given robot, and write that location to the blackboard. |
| `SetLocationState` | Open, close, lock or unlock a location. |

## Running the Demo

The demo world is a magical hall: two houses face each other across a number of narrow hallways, and each student (a robot) carries magical items from one end of the hall to the other, forever. Every student runs its own behavior executor.

```bash [Terminal]
ros2 launch auto_apms_simulation pyrobosim_hogwarts_launch.py
```

The students follow a plain sequence. They don't look at each other, so two of them may meet head-on in the same hallway.

Now start the students as [missions](../concept/mission-architecture.md) instead:

```bash [Terminal]
ros2 launch auto_apms_simulation pyrobosim_hogwarts_launch.py mission:=true
```

The mission configuration adds a contingency to the same behavior: the tree `IsHallwayOccupied` monitors whether a student has entered a hallway that someone else is already in, and the tree `Retreat` sends the student back where it came from until the hallway is free.

```yaml
MISSION:
  - auto_apms_simulation::hogwarts::EntryPoint

CONTINGENCY:
  auto_apms_simulation::hogwarts_contingency::IsHallwayOccupied: auto_apms_simulation::hogwarts_contingency::Retreat
```

The launch file accepts the arguments `student_num` (default `4`, at most `6`) and `hallway_num` (default `3`).

## Experimenting With Your Own Behaviors

The sandbox is meant to be changed. Open the trees in `behavior/` with [AutoAPMS Studio](https://autoapms.github.io/auto_apms_studio/docs/) or Groot2, change how the students decide, rebuild and launch again. Some ideas:

- Let a student check `GetRobotState` and go home when its battery runs low.
- Replace the retreat with waiting in front of the hallway, or let the houses take turns.
- Add another contingency to the mission configuration and watch which one wins.

To write a behavior of your own, register the trees in your package with the node manifest of the sandbox, just like the demo does:

```cmake [CMakeLists.txt]
auto_apms_behavior_tree_register_trees(
  behavior/my_trees.xml
  NODE_MANIFEST
  auto_apms_behavior_tree::behavior_tree_nodes
  auto_apms_simulation::behavior_tree_nodes
)
```
