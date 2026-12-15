---
order: 20
---
# Getting Started

Start leveraging the advantages of Behavior Trees 🌳 fully integrated with ROS 2 🤖.

> [!NOTE]
> Currently we support **Linux only**!.

## Installation

### Using deb packages

You may install the corresponding debian packages from ROS 2's apt repository:

<!-- markdownlint-disable-next-line MD036 -->
**Core API**

```bash
sudo apt install ros-$ROS_DISTRO-auto-apms-behavior-tree-core
```

<!-- markdownlint-disable-next-line MD036 -->
**Standard Nodes & Behavior Executor**

```bash
sudo apt install ros-$ROS_DISTRO-auto-apms-behavior-tree
```

<!-- markdownlint-disable-next-line MD036 -->
**CLI Tooling**

```bash
sudo apt install ros-$ROS_DISTRO-auto-apms-ros2behavior
```

<!-- markdownlint-disable-next-line MD036 -->
**Examples**

```bash
sudo apt install ros-$ROS_DISTRO-auto-apms-examples
```

### Build from Source

As an alternative approach, you can also build from source:

1. Create a [ROS 2 workspace](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Creating-A-Workspace/Creating-A-Workspace.html) and clone this repository

    ```bash
    mkdir ros2_ws && cd ros2_ws
    (mkdir src && cd src && git clone https://github.com/AutoAPMS/auto-apms.git)
    ```

1. Install all required dependencies. We assume that you already installed ROS 2 on your system

    ```bash
    rosdep init  # Skip this if rosdep has already been initialized
    rosdep update
    rosdep install --from-paths src --ignore-src -y
    ```

1. Build and install all packages required for `auto_apms_examples`

    ```bash
    colcon build --packages-up-to auto_apms_examples --symlink-install
    ```

1. Source the workspace to update your environment

    ```bash
    source install/setup.bash
    ```

## Run your first Behavior

Run your first behavior using `ros2 behavior` (recommended). This is an extension of the ROS 2 CLI introduced by the `auto_apms_ros2behavior` package

```bash
ros2 behavior run auto_apms_examples::demo::HelloWorld --blackboard name:=Turtle
```

![auto-apms-gif](https://github.com/user-attachments/assets/0039aa09-9448-4102-9eb3-38138a805728)

## Try the Integrations

Each integration has a short example that you can run on your machine after installing its package. The integration pages explain every step.

### PX4 Autopilot

Fly an x500 quadcopter in PX4 SITL with Gazebo: a behavior arms it, takes off, flies waypoints with the `GoToLocal` skill and lands. Another one flies back using vehicle commands only.

<!-- markdown-link-check-disable -->
<video class="autoapms-video" src="/videos/px4_demo.mp4" controls muted loop playsinline preload="metadata" aria-label="PX4 SITL with Gazebo: an x500 quadcopter flies waypoints controlled by AutoAPMS behavior trees"></video>
<!-- markdown-link-check-enable -->

[Run the PX4 example](../integration/px4.md#testing-in-simulation)

### Nav2

Drive Nav2's TurtleBot3 simulation with AutoAPMS navigators: send a regular `navigate_to_pose` goal, then run your own behavior that plans a path, follows it and looks around.

```bash [Terminal]
ros2 launch auto_apms_nav2 tb3_simulation_w_generic_bt_navigator_launch.py
```

<!-- markdown-link-check-disable -->
<video class="autoapms-video" src="/videos/nav2_demo.mp4" controls muted loop playsinline preload="metadata" aria-label="Nav2 TurtleBot3 simulation driven by AutoAPMS navigators and a composed behavior"></video>
<!-- markdown-link-check-enable -->

[Run the Nav2 example](../integration/nav2.md#testing-in-simulation)

### ros2_control

Call any ros2_control node on its own to inspect a running controller manager, for example to list its controllers or to check an interface value:

```bash [Terminal]
ros2 behavior node call auto_apms_ros2control::behavior_tree_nodes ListControllers
```

[Try the ros2_control nodes](../integration/ros2-control.md#trying-nodes-from-the-command-line)

### Simulation Sandbox

Prototype behaviors without any robot: in a PyRoboSim world, several robots cross a hall and retreat when the hallway ahead is occupied. The sandbox needs no physics engine and starts in seconds, so it is a good place to experiment with how your behaviors decide.

```bash [Terminal]
ros2 launch auto_apms_simulation pyrobosim_hogwarts_launch.py mission:=true
```

<!-- markdown-link-check-disable -->
<video class="autoapms-video" src="https://github.com/user-attachments/assets/c7a63a50-b064-4db2-97ab-4d81464374d6" controls muted loop playsinline preload="metadata" aria-label="PyRoboSim sandbox: robots cross a hall and retreat when the hallway ahead is occupied"></video>
<!-- markdown-link-check-enable -->

[Open the sandbox](../integration/simulation.md)
