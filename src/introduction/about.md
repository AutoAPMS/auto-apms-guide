---
order: 0
title: User Guide
sidebar: About
---

<!-- markdown-link-check-disable-next-line -->
[![AutoAPMS](/logo/autoapms_logo.svg)](https://github.com/AutoAPMS)

# User Guide & Documentation

<div class="autoapms-badges">
  <a href="https://index.ros.org/r/autoapms/#jazzy"><img src="https://img.shields.io/ros/v/jazzy/autoapms?&logo=ros&label=jazzy" alt="jazzy"></a>
  <a href="https://index.ros.org/r/autoapms/#lyrical"><img src="https://img.shields.io/ros/v/lyrical/autoapms?&logo=ros&label=lyrical" alt="lyrical"></a>
  <a href="https://index.ros.org/r/autoapms/#rolling"><img src="https://img.shields.io/ros/v/rolling/autoapms?&logo=ros&label=rolling" alt="rolling"></a>
</div>

Welcome developers, engineers and ROS 2 enthusiasts! 🎉

This is the official user guide and documentation for **AutoAPMS**: An *automated action planning and management system* for ROS 2.

AutoAPMS is a **heavily extensible** development framework for **behavior-based ROS 2 applications**. It embeds [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP) into ROS 2 and adds a deliberation layer on top of execution-level stacks such as PX4, ros2_control or Nav2. The core packages are written in C++ and a supplementary Python API exposes high-level features for scripting.

<!-- markdown-link-check-disable -->
<div class="autoapms-demo">
  <img class="on-dark" loading="lazy" src="/images/autoapms_demo_stage.svg" alt="AutoAPMS in short: an online request reaches a build handler plugin, the adapter to the executor, which composes a behavior tree from node plugins and a nested behavior that joins as one block; the executor runs it and the leaves act through ROS 2. First with built-in plugins, then with an application-specific build handler, nodes and nested behavior">
  <img class="on-light" loading="lazy" src="/images/autoapms_demo_stage_light.svg" alt="AutoAPMS in short: an online request reaches a build handler plugin, the adapter to the executor, which composes a behavior tree from node plugins and a nested behavior that joins as one block; the executor runs it and the leaves act through ROS 2. First with built-in plugins, then with an application-specific build handler, nodes and nested behavior">
</div>
<!-- markdown-link-check-enable -->

With AutoAPMS you can:

- **Wrap ROS 2 interfaces as tree nodes**: turn actions, services and topics into reusable node plugins, often with a few lines of YAML instead of C++.
- **Compose behaviors**: write trees in XML, edit them graphically, or generate them in C++ with the builder API and custom build handlers.
- **Ship behaviors as resources**: register trees, nodes and behaviors in CMake, install them with your package and look them up by name on any robot.
- **Execute and control at runtime**: start behaviors through ROS 2 actions, then pause, resume, halt or terminate them, and swap the behavior the executor runs.
- **Plan missions with contingencies**: combine behaviors into missions that react to contingencies and emergencies with dedicated fallback behaviors.
- **Script and deploy from anywhere**: use the `ros2 behavior` CLI, the Python API or the web-based [AutoAPMS Studio](https://github.com/AutoAPMS/auto_apms_studio).

## Explore the Documentation

You want to know more about the features of this framework and how to get started? Check out the following pages:

- ❓ [Why should I use it?](./why-autoapms.md)

    Read about the motivation behind AutoAPMS and its benefits.

- ⚙️ [Install AutoAPMS to your workspace](./getting-started.md)

    Install your development environment and get started.

- 🎓 [Learn the basics](../concept/fundamentals.md)

    Learn how to create and execute behaviors/missions.

- 🚀 [Create your first behavior](../tutorial/creating-a-behavior-from-scratch.md)

    Get familiar with the software by following this step-by-step guide.

::: info

This website hosts the "human-readable" documentation of the project. For all the details regarding the C++ implementation, refer to the [**API Documentation**](https://autoapms.github.io/auto-apms/index.html).

:::

## Ecosystem

AutoAPMS connects to established ROS 2 stacks through dedicated extensions:

- [auto-apms-px4](https://github.com/AutoAPMS/auto-apms-px4): behavior tree nodes and modes for the PX4 Autopilot ([integration guide](../integration/px4.md))
- [auto_apms_ros2control](https://github.com/AutoAPMS/auto_apms_ros2control): plugins and extensions for ros2_control ([integration guide](../integration/ros2-control.md))
- [auto_apms_nav2](https://github.com/AutoAPMS/auto_apms_nav2): navigator plugins and behavior tree nodes for Nav2 ([integration guide](../integration/nav2.md))
- [auto_apms_simulation](https://github.com/AutoAPMS/auto_apms_simulation): a PyRoboSim sandbox for prototyping behaviors and experimenting with reasoning ([sandbox guide](../integration/simulation.md))

Find the full list of repositories, including AutoAPMS Studio, at [github.com/AutoAPMS](https://github.com/AutoAPMS#repositories).

## Related Projects

AutoAPMS was inspired by the following projects:

- [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP)

- [BehaviorTree.ROS2](https://github.com/BehaviorTree/BehaviorTree.ROS2)

Thanks for all the great work from the associated maintainers and contributors that made this project possible!
