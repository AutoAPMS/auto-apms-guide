---
order: 10
sidebar: Behavior Trees
---
# About Behavior Trees

<script setup>
import InspectionTree from '../../.vitepress/theme/InspectionTree.vue'
</script>

The [behavior tree paradigm](https://arxiv.org/abs/1709.00084) is commonly used in robotics for modeling transitions between different skills, actions or tasks (those terms are often used interchangeably). Behavior trees offer a flexible syntax for defining how to achieve a specific goal. Therefore, they are perfectly suited for creating robotic behaviors as well as for task planning. We adopt the C++ implementation offered by [BehaviorTree.CPP](https://www.behaviortree.dev/).

This page explains what behavior trees consist of and how they are executed, and then what makes them reliable in real-time systems.

## Structure

Generally speaking, behavior trees are composed of nodes (not ROS 2 nodes, but behavior tree specific nodes) that are assembled relative to each other's position. They are considered the building blocks of a behavior tree. Various different types of nodes have been defined by different research. We stick to the following definition:

| Node Type | Number of Children | Description |
| --- | :---: | --- |
| **Control** | At least 1 | Passes the tick to its children based on certain rules and takes each child's result **status** into account. |
| **Decorator** | Exactly 1 | Executes a certain function before or after passing the tick to its child. |
| **Condition** | Exactly 0 | Used for determining if a certain condition is met or not. |
| **Action** | Exactly 0 | Performs work in a synchronous or asynchronous manner. |

As you can see, **Control** and **Decorator** nodes are allowed to have nodes as children, so there is a parent-child relation. This property makes behavior trees hierarchically structured.

## Execution

When we speak of "ticking" a behavior tree node, it means that we invoke the tick callback that is implemented by each node. By convention, the behavior tree propagates the tick from top to bottom and left to right and the invoked function always returns one of the following statuses:

| Status | Meaning |
| --- | --- |
| **SUCCESS** or **FAILURE** | The node finished executing and the job either succeeded or failed. |
| **RUNNING** | The node needs more time to determine the final result. This enables asynchronous execution. |
| **SKIPPED** | Special status for indicating that the parent node should not tick this node and proceed to the next one. |

A node whose task takes longer returns **RUNNING** instead of waiting. This way, the tree can take care of several things at once and react to changes in the meantime. The [behavior executor](./behavior-executor.md) ticks the tree again and again, until the node at the top returns a final result.

If a node is still **RUNNING** but no longer needed, its parent **halts** it. For example, a `Timeout` halts its child as soon as the time is over. The child then stops what it is doing, e.g. by canceling an action.

## Example

An inspection robot should go to a machine and take a picture of it. If its battery is low or if something fails, it should go to the charger instead. This behavior tree does exactly that:

<InspectionTree>

1. Every tick starts at the root and goes to `Fallback`, which tries its children one after the other until one of them succeeds. It begins with `Sequence`.
2. `Sequence` goes through its children as long as they succeed. The first one, `ScriptCondition`, immediately returns **SUCCESS** if the battery is charged enough.
3. `NavigateTo` is **RUNNING** until the robot has arrived at the machine. In the meantime, `Sequence` and `Fallback` are **RUNNING** as well.
4. `TakePicture` may fail, so `RetryUntilSuccessful` gives it up to three attempts. If one of them succeeds, `Sequence` and `Fallback` return **SUCCESS**, and the inspection is done.
5. If any child of `Sequence` returns **FAILURE**, `Sequence` does so too. `Fallback` then ticks its second child, and the robot goes to the charger. When it has arrived, `Fallback` returns **SUCCESS**.

</InspectionTree>

The animation shows a run in which all three attempts fail. The statuses only change where the tick is. Between two ticks, only the robot moves. In reality, the ticks follow each other much faster, by default ten times per second.

The tree uses all four types of nodes: `Fallback` and `Sequence` are control nodes, `RetryUntilSuccessful` is a decorator, `ScriptCondition` is a condition, and `NavigateTo` and `TakePicture` are actions. Only the two actions are specific to this robot, all other nodes are built in. `battery` is an entry of the **blackboard**, which the nodes of a tree use to exchange data. For simplicity, the node that writes it isn't shown.

A behavior tree can also be represented using a specific [XML schema](https://www.behaviortree.dev/docs/learn-the-basics/xml_format) designed for storing exactly this information in a machine readable format. Most importantly, this makes behavior tree configurations **serializable**. Here is the XML for the tree above:

```xml
<root BTCPP_format="4"
      main_tree_to_execute="Inspection">

  <BehaviorTree ID="Inspection">
    <Fallback>
      <Sequence>
        <ScriptCondition code="battery > 0.3"/>
        <NavigateTo target="machine"/>
        <RetryUntilSuccessful num_attempts="3">
          <TakePicture/>
        </RetryUntilSuccessful>
      </Sequence>
      <NavigateTo target="charger"/>
    </Fallback>
  </BehaviorTree>

</root>
```

This tree checks the battery only once, before the robot sets off. [Long-Running Tasks](#long-running-tasks) shows how to keep an eye on it along the way.

## Behavior Trees in Real-Time Systems

So far, we only looked at what a behavior tree does, but not when. In a real-time system, a correct result is only useful if it is available in time. Behavior trees are a good fit for the part of such a system that makes the decisions: **the behavior tree decides what happens next, and other components carry it out.** A well-designed behavior is deterministic and can be very reliable. This section explains what that depends on.

### Reliability

**The logic of a behavior tree is always deterministic.** As described [above](#execution), its nodes are ticked one after the other in a fixed order. The behavior executor does this on a single thread. If the nodes return the same results, the tree makes the same decisions. This makes a behavior easy to understand, to test and to reproduce.

**Everything else depends on the nodes you use.** A tree is as reliable as the nodes it is composed of: a cycle takes as long as the nodes that are ticked in it, and a single node that blocks delays all others. Compose your behaviors carefully, and only use nodes that

- return quickly and never wait in a tick,
- can be [halted](#halting) at any time without blocking,
- report a failure if something goes wrong, so that the tree can react to it.

The [nodes AutoAPMS provides for ROS 2](../tutorial/implementing-behavior-tree-nodes.md) are designed for this. Some of the native nodes of BehaviorTree.CPP have a weakness here: they block the cycle while they halt a running child, or even halt it on another thread. **AutoAPMS replaces these nodes**, which makes behaviors more reliable and halting consistent. You can use them like the originals. See [Halting](#halting) for details and for the few cases that still block.

### Boundaries

The behavior executor ticks the tree in regular [cycles](./behavior-executor.md#execution-cycle). With carefully chosen nodes, these cycles are short. Like any ordinary process, however, the executor shares the computer with others, so a cycle may occasionally start or finish late. For making decisions, this usually doesn't matter. This leads to a simple rule: **if a task can't tolerate a single late cycle, it doesn't belong in a behavior tree.**

<div class="autoapms-columns">

::: tip Belongs in a behavior tree

- **Decisions:** choosing what to do next based on what is currently known
- **Coordination:** running tasks one after the other, at the same time or as alternatives
- **Reactions:** adapting the plan to events, if this may happen one cycle later
- **Supervision:** limiting, stopping, repeating or replacing tasks that don't go as planned

:::

::: danger Doesn't belong in a behavior tree

- **Closed-loop control:** needs a short and exactly constant period. Use a dedicated controller, e.g. with [ros2_control](../integration/ros2-control.md).
- **Long computations:** take longer than a cycle. [Move them to a ROS 2 node](./fundamentals.md#about-implementing-skills) and start them as an action.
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
2. **Start and add behaviors before it matters.** [Starting a behavior](../tutorial/deploying-behaviors.md) creates its tree and blocks the main loop until then: each node with a ROS 2 interface waits for its counterpart for up to `wait_timeout` (5 s by default). Adding a behavior with [`SetBehavior`](./behavior-executor.md#setbehavior) also happens in the main loop, so [preload the library](./behavior-executor.md#preloading-the-library) at startup instead.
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

In the [example](#example) above, the robot doesn't notice if the battery gets low on the way, and it may take forever to reach the machine. With `While` and `Timeout`, it goes to the charger in both cases:

```xml
<Fallback>
  <While code="battery > 0.3">
    <Sequence>
      <Timeout msec="60000">
        <NavigateTo target="machine"/>
      </Timeout>
      <RetryUntilSuccessful num_attempts="3">
        <TakePicture/>
      </RetryUntilSuccessful>
    </Sequence>
  </While>
  <NavigateTo target="charger"/>
</Fallback>
```

Use `While` instead of the precondition `_while`. Both do the same, but `_while` is built into BehaviorTree.CPP and blocks the cycle until the child is halted. If the condition isn't a script but a node, use `ReactiveSequence`.

`While` evaluates its condition on every tick. The condition is a [script](https://www.behaviortree.dev/docs/guides/scripting), so the blackboard entries it uses must be updated while the child is running, for example by a subscriber node in a parallel branch. If the condition is false at the beginning, the child isn't started. Once `While` has begun to halt its child, it finishes doing so, even if the condition is true again.

Both nodes are `RUNNING` until the child is halted. In this example, the robot never sets off to the charger while its way to the machine is still being canceled. To use `While`, add `auto_apms_behavior_tree::behavior_tree_nodes` to the [node manifest](../tutorial/implementing-behavior-tree-nodes.md#referring-to-node-manifests) of your behavior. `Timeout` is always available.

### Halting

The node that halts its child decides whether the cycle is blocked in the meantime:

| | `halt()` | `tryHalt()` |
| :--- | :--- | :--- |
| **Returns** | When everything is halted | Immediately, `true` once everything is halted |
| **Main loop** | Blocked until then | Keeps running |
| **Other branches of the tree** | Not ticked until then | Still ticked |
| **Several running actions** | Canceled one after the other | Canceled at the same time |
| **Used by** | The precondition `_while` | `While`, `Timeout`, `ReactiveSequence`, `ReactiveFallback`, `Parallel`, `WhileDoElse`, `Switch2` to `Switch6`, `Finally` and the behavior executor itself |

With `halt()`, a single tick may last up to three times the `request_timeout` of each action node that is canceled: the node waits for the response to the goal, for the response to the cancel request and for the result. This is only acceptable if nothing depends on the cycle being on time.

::: warning Halted doesn't always mean stopped
Both functions only wait for an action server until `request_timeout` is over. If the server doesn't respond, the tree continues, although the action might still be running. Tasks that must never overlap need a server that ensures this itself.
:::

While one of these nodes is halting a child, it is `RUNNING` and doesn't tick its other children. For example, a `ReactiveFallback` only goes on when the child it interrupted is halted. If nothing needs time to halt, everything happens in the same tick, as in BehaviorTree.CPP.

**Some nodes block nevertheless**, because they do their work while they are being halted. Avoid them above or within long-running tasks:

- A node derived from `BT::ThreadedAction` waits until its thread is finished.
- `TryCatch` (with `catch_on_halt`) ticks its cleanup only once and halts it if it isn't finished by then. If the cleanup is an action, it waits until the action is canceled. To clean up when a task is halted, use `Finally` instead.

#### Cleaning Up

Use `Finally` to clean up after a task, for example to release a tool. It runs its first child and then the second one, the cleanup, no matter whether the first child succeeds, fails or is halted:

```xml
<Finally>
  <NavigateTo target="machine"/>
  <ReleaseTool/>
</Finally>
```

If `Finally` is halted, it first halts its first child and then ticks the cleanup until it is finished, while the main loop keeps running. So the cleanup may be a service or an action. This also applies if the behavior is terminated. By default, there is no time limit. With `halt_timeout_msec`, the cleanup is halted if it takes longer.

This requires that the node which halts `Finally` uses `tryHalt()`. The precondition `_while` doesn't: the cleanup is then ticked only once, or the cycle is blocked for up to `halt_timeout_msec`. Also note that [`ros2 behavior run`](../reference/ros2behavior.md#ros2-behavior-run) waits for 3 seconds at most if you stop it with `Ctrl+C`.

#### Halting a Child in Your Own Node

This only concerns you if you [implement a control or decorator node](../tutorial/implementing-behavior-tree-nodes.md) that stops a running child itself. If it uses `tryHalt()`, it returns `RUNNING` until its child is halted and doesn't tick the child in the meantime. This is how `Timeout` does it:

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

## Next Steps

Now that you know what we mean when talking about behavior trees and what makes them reliable, the tutorials show you how to put this into practice:

1. 🎓 [Implement custom behavior tree nodes](../tutorial/implementing-behavior-tree-nodes.md) that access the skills of your application
2. 🎓 [Build a behavior tree](../tutorial/building-behavior-trees.md) with them
3. 🎓 [Deploy the behavior](../tutorial/deploying-behaviors.md) with the [behavior executor](./behavior-executor.md)
