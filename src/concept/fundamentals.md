---
order: 0
---
# Fundamentals

Before starting with the tutorials you should make yourself familiar with the fundamental concepts. This page outlines the most important definitions and design decisions you need to know about.

## Framework Design

AutoAPMS adopts the behavior tree implementation provided by [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP) and embeds it into the ROS 2 ecosystem so that developers have a much easier time writing custom behaviors and distributing them in a ROS 2 workspace. **The goal is to make it significantly more user-friendly and less error prone to develop autonomous robotics with behavior trees**.

The illustration below should give you an idea of how to apply the framework to your system and how to use it for creating custom applications.

<!-- markdown-link-check-disable -->
<div class="autoapms-arch">
  <img src="/images/autoapms_architecture.svg" alt="AutoAPMS architecture: the application sits on AutoAPMS, which connects BehaviorTree.CPP and ROS 2">
</div>
<!-- markdown-link-check-enable -->

## Understanding Behaviors

In robotics, the term *behavior* refers to the pattern of actions or responses carried out by an automated system to achieve a specific goal. Behaviors can be very simple (like avoiding obstacles) or complex (like following a person or coordinating with other robots). A popular paradigm widely used for designing such plans of action is the [behavior tree](./behavior-trees.md). Behavior trees are hierarchical structures that allow users to intuitively define missions by arranging simple building blocks and create arbitrarily complex applications using model-based programming. AutoAPMS adopts this paradigm and makes it a first class citizen for modeling behaviors.

For communicating behaviors with robots, we introduce a rather abstract but flexible pipeline. The intention behind this is to give developers the opportunity to design specialized behavior definition schemas that best suit their needs. In other words, **AutoAPMS allows for customizing the behavior tree build workflow** that is triggered by the user when launching a behavior. We define a behavior using

1. A behavior **build request** that holds the information about the action plan designed for a specific use-case (according to a user-defined schema)

1. A behavior **build handler** that knows the schema the build request is encoded in and builds the behavior tree accordingly

1. *Optional:* An **entry point** that specifies the root of the behavior tree

1. *Optional:* A **node manifest** that maps the behavior's building blocks with the correct plugins

![Behavior Definition](./behavior_definition.svg)

The standard way of defining behaviors is using an [XML schema](https://www.behaviortree.dev/docs/learn-the-basics/xml_format) that explicitly states the relation between each individual behavior tree node. In this case, the corresponding build handler can directly create the tree by parsing the build request (formatted XML string) using the [`TreeDocument`](https://autoapms.github.io/auto-apms/classauto__apms__behavior__tree_1_1core_1_1TreeDocument.html) class that encapsulates the C++ behavior tree building functionality. This workflow can be adopted by using one of the [commonly used behavior build handlers](./common-resources.md#behavior-build-handlers) that are available out of the box. If you would like to introduce custom behavior tree building algorithms, you can [implement your own build handlers](../tutorial/building-behavior-trees.md#using-treebuildhandler).

The combination of a build request, a build handler and optionally an entry point and a node manifest is considered a single behavior. Altogether, they uniquely define the pattern of actions for a robotic system. Typically, they should be installed as resources in your ROS 2 workspace using the CMake macro [`auto_apms_behavior_tree_register_behavior`](../reference/cmake.md#register-behavior). All registered behaviors can be conveniently managed using the [`ros2behavior` CLI](../reference/ros2behavior.md).

## Task-Level Control

AutoAPMS introduces a unique system architecture for coordinating robot missions. This architecture focuses on separating concerns and provide high modularity. This allows developers to seamlessly integrate their application with our behavior executor and easily extend the system in the process. We advocate the following control model based on clients and servers for individual tasks that need to be coordinated in order to achieve the desired goal:

![AutoAPMS System Architecture](./system-architecture.gif)

This model assumes that the developer provides robotic skills/capabilities offering certain functions for achieving user-defined goals. We distinguish between AutoAPMS's behavior domain (for the clients) and the application specific user domain (for the servers). It's common practice to use [ROS 2 nodes](https://docs.ros.org/en/jazzy/Concepts/Basic/About-Nodes.html) to implement skills within the user domain acting as servers for specific functions. These nodes typically incorporate [ROS 2 interfaces](https://docs.ros.org/en/jazzy/Concepts/Basic/About-Interfaces.html) which allows other entities to query the respective functionality. Regarding behavior trees, it is the individual building blocks, the behavior tree nodes, which act as clients.

## Development Workflow

When developing robotic applications according to the presented system architecture, the user should stick to this fundamental workflow:

1. Implement custom **behavior tree nodes** to access the skills provided by your application.

    🎓 [How to implement custom behavior tree nodes](../tutorial/implementing-behavior-tree-nodes.md)

2. Assemble those nodes by building a **behavior tree**.

    🎓 [How to build behavior trees](../tutorial/building-behavior-trees.md)

3. **Deploy the behavior** you defined and launch your application.

    🎓 [How to deploy behaviors](../tutorial/deploying-behaviors.md)

The provided tutorials demystify the complex development process and teach you how to systematically approach each of those tasks. We recommend sticking to our conventions from start to end. Ultimately, you'll be able to bring your robot to life and make it accomplish any task you want.

In case you cannot build on skills/capabilities that have already been implemented for your specific use case, you must create them yourself. See [About Implementing Skills](#about-implementing-skills) for more info.

::: tip Want a full example?
If you're just about to start and have never worked with AutoAPMS before, let us walk you through on [how to create a behavior from scratch](../tutorial/creating-a-behavior-from-scratch.md). This allows you to familiarize yourself with the fundamental workflow before you dig deeper into each individual development step.
:::

## About Implementing Skills

ROS 2 allows the user to implement [actions](https://docs.ros.org/en/jazzy/Concepts/Basic/About-Actions.html), [services](https://docs.ros.org/en/jazzy/Concepts/Basic/About-Services.html) and simple [topic](https://docs.ros.org/en/jazzy/Concepts/Basic/About-Topics.html) publishers or subscribers. With these concepts, robots are able to execute arbitrarily complex jobs. However, it is important to think about what a robot should be capable of and how these skills should be accessed before starting to write software. With AutoAPMS, it's crucial to have a well designed fundamental layer of execution since its higher level concepts like behavior trees and missions systematically build upon the lower level functionality. Developing the ROS 2 nodes required for your specific application is probably the most complex development task. Here are some generally applicable guidelines:

- **Keep it simple**

  It's better to have fewer nodes and interfaces. You should rather enable using actions or services in many ways, but keep it intuitive for the user.

- **Separate responsibilities**

  You should achieve a high level of modularity within your system. This means that you need to implement nodes that serve a specific purpose, but one purpose only.

- **Write reusable code**

  It's desirable to distinguish between core functionality and ROS 2 specific code. Reduce the amount of local calculation and keep your ROS 2 nodes lightweight.

AutoAPMS provides a convenient [action server wrapper](https://autoapms.github.io/auto-apms/classauto__apms__util_1_1ActionWrapper.html) that you may inherit from to create custom robot skills. It helps you with the troublesome process of asynchronously handling incoming requests. You simply have to overwrite the virtual methods according to the documentation. Refer to [`SimpleSkillServer`](../tutorial/creating-a-behavior-from-scratch.md#server) for an example.

Creating skills using services or topic publishers/subscribers is much simpler. We don't provide any helpers in this case. Refer to the official ROS 2 tutorials for [writing a simple service](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Service-And-Client.html#write-the-service-node) respectively [writing a simple publisher and subscriber](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Cpp-Publisher-And-Subscriber.html) if you need to learn more.

## Behavior Trees in Real-Time Systems

In a real-time system, a correct result is only useful if it is available in time. Behavior trees are a good fit for the part of such a system that makes the decisions: **the behavior tree decides what happens next, and other components carry it out.** A well-designed behavior is deterministic and can be very reliable. This section explains what that depends on.

### Reliability

**The logic of a behavior tree is always deterministic.** Its nodes are ticked one after the other, in a fixed order and on a single thread. If the nodes return the same results, the tree makes the same decisions. This makes a behavior easy to understand, to test and to reproduce.

**Everything else depends on the nodes you use.** A tree is as reliable as the nodes it is composed of: a cycle takes as long as the nodes that are ticked in it, and a single node that blocks delays all others. Compose your behaviors carefully, and only use nodes that

- return quickly and never wait in a tick,
- can be halted at any time without blocking,
- report a failure if something goes wrong, so that the tree can react to it.

The [nodes AutoAPMS provides for ROS 2](../tutorial/implementing-behavior-tree-nodes.md) are designed for this. Some of the native nodes of BehaviorTree.CPP have a weakness here: they block the cycle while they halt a running child, or even halt it on another thread. **AutoAPMS replaces these nodes**, which makes behaviors more reliable and halting consistent. You can use them like the originals. See [Halting](#halting) for details and for the few cases that still block.

### Boundaries

The behavior executor ticks the tree in regular [cycles](./behavior-executor.md#execution-cycle). With carefully chosen nodes, these cycles are short. Like any ordinary process, however, the executor shares the computer with others, so a cycle may occasionally start or finish late. For making decisions, this usually doesn't matter. This leads to a simple rule: **if a task can't tolerate a single late cycle, it doesn't belong in a behavior tree.**

<div class="autoapms-columns">

::: tip ✅ Belongs in a behavior tree

- **Decisions:** choosing what to do next based on what is currently known
- **Coordination:** running tasks one after the other, at the same time or as alternatives
- **Reactions:** adapting the plan to events, if this may happen one cycle later
- **Supervision:** limiting, stopping, repeating or replacing tasks that don't go as planned

:::

::: danger ❌ Doesn't belong in a behavior tree

- **Closed-loop control:** needs a short and exactly constant period. Use a dedicated controller, e.g. with [ros2_control](../integration/ros2-control.md).
- **Long computations:** take longer than a cycle. Move them to a ROS 2 node and start them as an action.
- **Data processing:** the tree only looks at data once per cycle. Let a ROS 2 node process it, and only pass on the result.
- **Safety functions:** must not depend on any other component. Use a separate system that is designed for them.

:::

</div>

### Timing

The tree is ticked exactly once per cycle. This determines how fast it can be:

| Situation | Timing |
| :--- | :--- |
| A message arrives | The tree reacts in the next cycle, so it takes up to one [`tick_rate`](./behavior-executor.md#configuration-parameters) interval and the duration of the cycle |
| A node calls a service or an action | At least one cycle, because the response is only read in the next one |
| A `Sequence` or `Fallback` has children that finish immediately | All of them run in the same tick, so their durations add up. `AsyncSequence` and `AsyncFallback` run one of them per tick |
| `Repeat`, `RetryUntilSuccessful` or `KeepRunningUntilFailure` has a child that finishes immediately | One repetition per cycle |
| A cycle takes longer than the interval | The missed cycles are dropped. The executor doesn't catch up on them |

### Requirements

If you follow these rules, the cycles stay short and the behavior reacts in time:

1. **Never wait in a tick.** Start something, return `RUNNING`, and check for the result in the next tick. This also applies to callbacks of tree nodes and to everything else that runs in the main loop.
2. **Start and add behaviors before it matters.** Starting a behavior creates its tree and blocks the main loop until then: each node with a ROS 2 interface waits for its counterpart for up to `wait_timeout` (5 s by default). Adding a behavior with [`SetBehavior`](./behavior-executor.md#setbehavior) also happens in the main loop, so [preload the library](./behavior-executor.md#preloading-the-library) at startup instead.
3. **Use fixed names for topics, services and actions.** If a name comes from the blackboard, the node can only connect when it is ticked. Then, `wait_timeout` blocks the tick.
4. **Choose the interval deliberately.** It must be longer than the longest cycle and shorter than the reaction time you need. Measure the duration of the cycle on the target computer and under full load.
5. **Limit every wait.** Set `request_timeout` in the [node manifest](./common-resources.md#behavior-tree-node-manifests), and use `Timeout` for everything that may take forever.
6. **Give every component a defined behavior of its own.** In a distributed system, connections can break and processes can end. A component that carries out tasks should know what to do if it doesn't receive any instructions, whatever the reason.
7. **Keep other work away from the executor.** Its main loop also executes all other callbacks of the node. Don't connect Groot2 during operation (`groot2_port: -1`), because a breakpoint stops the tick.

### Long-Running Tasks

Many tasks take far longer than one cycle, and they often have to be stopped early. Stopping takes time as well if the task must first reach a state in which it can be left. In AutoAPMS, this doesn't block the cycle if you use the right nodes. **We recommend these two decorators for all long-running tasks in real-time systems:**

| Node | Halts its child if | Then returns |
| :--- | :--- | :--- |
| `While` | A condition is false | `SKIPPED` |
| `Timeout` | The time is over | `FAILURE` |

```xml
<Fallback>
  <While code="battery > 0.3">
    <Timeout msec="60000">
      <DriveToGoal/>
    </Timeout>
  </While>
  <ReturnHome/>
</Fallback>
```

Use `While` instead of the precondition `_while`. Both do the same, but `_while` is built into BehaviorTree.CPP and blocks the cycle until the child is halted. If the condition isn't a script but a node, use `ReactiveSequence`.

`While` evaluates its condition on every tick. The condition is a [script](https://www.behaviortree.dev/docs/guides/scripting), so the blackboard entries it uses must be updated while the child is running, for example by a subscriber node in a parallel branch. If the condition is false at the beginning, the child isn't started. Once `While` has begun to halt its child, it finishes doing so, even if the condition is true again.

Both nodes are `RUNNING` until the child is halted. In this example, `ReturnHome` never starts while `DriveToGoal` is still being canceled. To use `While`, add `auto_apms_behavior_tree::behavior_tree_nodes` to the node manifest of your behavior. `Timeout` is always available.

### Halting

The node that halts its child decides whether the cycle is blocked in the meantime:

| | `halt()` | `tryHalt()` |
| :--- | :--- | :--- |
| **Returns** | When everything is halted | Immediately, `true` once everything is halted |
| **Main loop** | Blocked until then | Keeps running |
| **Other branches of the tree** | Not ticked until then | Still ticked |
| **Several running actions** | Canceled one after the other | Canceled at the same time |
| **Used by** | The precondition `_while` | `While`, `Timeout`, `ReactiveSequence`, `ReactiveFallback`, `Parallel`, `WhileDoElse`, `Switch2` to `Switch6` and the behavior executor itself |

With `halt()`, a single tick may last up to three times the `request_timeout` of each action node that is canceled: the node waits for the response to the goal, for the response to the cancel request and for the result. This is only acceptable if nothing depends on the cycle being on time.

::: warning Halted doesn't always mean stopped
Both functions only wait for an action server until `request_timeout` is over. If the server doesn't respond, the tree continues, although the action might still be running. Tasks that must never overlap need a server that ensures this itself.
:::

While one of these nodes is halting a child, it is `RUNNING` and doesn't tick its other children. For example, a `ReactiveFallback` only goes on when the child it interrupted is halted. If nothing needs time to halt, everything happens in the same tick, as in BehaviorTree.CPP.

**Some nodes block nevertheless**, because they do their work while they are being halted. Avoid them above or within long-running tasks:

- A node derived from `BT::ThreadedAction` waits until its thread is finished.
- `Finally` ticks its cleanup for up to `halt_timeout_msec`.
- `Finally` and `TryCatch` (with `catch_on_halt`) halt their cleanup right away if it isn't finished in time. If the cleanup is an action, they wait until it is canceled.

#### Halting a Child in Your Own Node

A control or decorator node that uses `tryHalt()` returns `RUNNING` until its child is halted and doesn't tick the child in the meantime. This is how `Timeout` does it:

```cpp
#include "auto_apms_behavior_tree_core/node.hpp"

using auto_apms_behavior_tree::core::tryHalt;

if (expired) {
  if (!tryHalt(*child_node_)) return BT::NodeStatus::RUNNING;  // Try again in the next tick
  resetChild();
  return BT::NodeStatus::FAILURE;
}
```

#### Writing a Node That Needs Time to Halt

`RosActionNode` works with both functions, and you don't have to implement anything. If you write a node that waits for something else in `halt()`, let it inherit from one of the base classes for ROS 2 nodes, for example `RosActionNodeBase`, and override `prepareHalt()`. `tryHalt()` calls it once per tick until it returns `true`, and only then `halt()`:

```cpp
bool prepareHalt() override
{
  if (!stop_requested_) requestStop();  // Sets stop_requested_, which must be reset when the node starts again
  return hasStopped();                  // Only checks, never waits
}
```

`halt()` must still work on its own, because not every parent uses `tryHalt()`.
