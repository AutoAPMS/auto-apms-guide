---
order: 20
---
# Behavior Executor

The behavior executor or sometimes also referred to as behavior engine is a core concept of this project. Thanks to the generic [definition of behaviors](./fundamentals.md#behavior-definition) in AutoAPMS, it can be flexibly used to execute various categories of behaviors.

Internally, the executor relies on behavior trees for task planning. Each request for starting a behavior leads to a behavior tree being created. It's up to the [build handler](#behavior-build-handler) to interpret the incoming request and build the behavior tree accordingly.

The behavior executor is represented by the [`TreeExecutorNode`](https://autoapms.github.io/auto-apms/classauto__apms__behavior__tree_1_1TreeExecutorNode.html) class. This central ROS 2 node offers a universal interface for dynamically deploying behaviors at runtime.

## Executor Classes

`TreeExecutorNode` is the executor you get when you run `ros2 behavior run` or start the `tree_executor` executable. It is the most specialized class of a small hierarchy. Each level adds one feature, so you can build your own executor on the level that fits your application:

| Class | Adds | Typical use |
| :--- | :--- | :--- |
| [`TreeExecutorBase`](https://autoapms.github.io/auto-apms/classauto__apms__behavior__tree_1_1TreeExecutorBase.html) | The execution routine: ticking a tree at a given rate, pausing, halting and terminating it | Executing a `BT::Tree` you created yourself |
| [`GenericTreeExecutorNode`](https://autoapms.github.io/auto-apms/classauto__apms__behavior__tree_1_1GenericTreeExecutorNode.html) | Build handlers, the [`CommandTreeExecutor`](#commandtreeexecutor) action, the [behavior library](#setbehavior), [global blackboard](#global-blackboard) and [scripting enum](#scripting-enums) parameters, and the [configuration parameters](#configuration-parameters) | Executors that are started by your own code or by an event your node observes |
| [`ActionBasedTreeExecutorNode<ActionT>`](https://autoapms.github.io/auto-apms/classauto__apms__behavior__tree_1_1ActionBasedTreeExecutorNode.html) | An action server of a type you choose, whose goals start the execution | Executors that are triggered by a domain-specific action, e.g. a `NavigateToPose` goal |
| [`TreeExecutorNode`](https://autoapms.github.io/auto-apms/classauto__apms__behavior__tree_1_1TreeExecutorNode.html) | The standard [`StartTreeExecutor`](#starttreeexecutor) action | General-purpose deployment of behaviors |

A derived class of `GenericTreeExecutorNode` starts a behavior by calling `startExecution` with a build request, or with a finished `BT::Tree` if it wants to build the tree ahead of time. It can also store trees with `setBehavior` and start them later with `startExecutionFromLibrary` (see [`SetBehavior`](#setbehavior)). Two virtual hooks let it adjust every tree the executor builds: `preBuild` is called before the build handler creates the tree (e.g. to register additional nodes or to fill the blackboard), and `postBuild` is called once the tree exists (e.g. to attach loggers). Two more hooks concern the behavior library, and both reject a behavior by throwing an exception: `onSetBehaviorRequest` is called when the `SetBehavior` service receives a request, before anything is built, and `onSetBehavior` once the trees are verified and part of the library (e.g. to build a tree ahead of time). If `onSetBehavior` throws, the library is restored. A derived class of `ActionBasedTreeExecutorNode` implements `getTreeConstructorFromGoal` to translate an action goal into a tree and may override `shouldAcceptGoal`, `onAcceptedGoal`, `onExecutionStarted` and `onGoalExecutionTermination`.

### Executor Options

The constructors accept a [`TreeExecutorNodeOptions`](https://autoapms.github.io/auto-apms/classauto__apms__behavior__tree_1_1TreeExecutorNodeOptions.html) object that enables or disables individual features:

```cpp
#include "auto_apms_behavior_tree/executor/generic_executor_node.hpp"

using namespace auto_apms_behavior_tree;

auto options = TreeExecutorNodeOptions(rclcpp::NodeOptions())
  .enableCommandAction(false)                       // No CommandTreeExecutor action
  .enableGlobalBlackboardParameters(true, false)    // bb.* parameters only at startup, not at runtime
  .enableScriptingEnumParameters(true, false)       // enum.* parameters only at startup, not at runtime
  .enableSetBehaviorService(false)                  // No set_behavior service (the library stays usable from C++)
  .setDefaultBuildHandler("auto_apms_behavior_tree::TreeFromResourceBuildHandler");
```

The executor can also live inside a ROS 2 node that already exists, for example a node that has its own parameters and interfaces. Pass the node's shared pointer to the constructor instead of a name. By default, the executor removes all parameters it does not know when it starts, so that misspelled parameters do not go unnoticed. If the node declares its own parameters, disable this with `enableStrictUnkownParameterRemoval(false)`. The [PX4 behavior mode executor](../integration/px4.md#behavior-mode-executor) is built exactly this way: it combines a `GenericTreeExecutorNode` with a PX4 mode executor in one node.

### Executor Components

`auto_apms_behavior_tree` registers several preconfigured executors as [ROS 2 components](https://docs.ros.org/en/jazzy/Concepts/Intermediate/About-Composition.html). They differ only in which parameters they accept:

| Component | Accepts |
| :--- | :--- |
| `auto_apms_behavior_tree::TreeExecutorNode` | Everything described on this page |
| `auto_apms_behavior_tree::NoUndeclaredParamsExecutorNode` | No `bb.*` or `enum.*` parameters |
| `auto_apms_behavior_tree::OnlyBlackboardParamsExecutorNode` | `bb.*` but no `enum.*` parameters |
| `auto_apms_behavior_tree::OnlyScriptingEnumParamsExecutorNode` | `enum.*` but no `bb.*` parameters |
| `auto_apms_behavior_tree::OnlyInitialBlackboardParamsExecutorNode` | `bb.*` parameters at startup only |
| `auto_apms_behavior_tree::OnlyInitialScriptingEnumParamsExecutorNode` | `enum.*` parameters at startup only |

## Execution Cycle

The behavior executor does all its work on a single thread. While a behavior tree is executing, this thread repeats the same cycle, once per [`tick_rate`](#configuration-parameters) interval:

```mermaid
flowchart LR
    A["<b>1. Empty the inbox</b><br/>handle messages<br/>for the tree nodes"] --> B["<b>2. Tick</b><br/>tick or halt<br/>the tree"]
    B --> C["<b>3. Main loop</b><br/>serve actions, services<br/>and parameters"]
    C -- "next interval" --> A
    style B fill:#42b88333,stroke:#42b883
```

- The **main loop** is what spins the ROS 2 node, e.g. `rclcpp::spin(node)`. A timer in it starts each cycle.
- The **inbox** holds everything that arrives for the behavior tree nodes: messages of their subscriptions, responses of services, and the responses, feedback and results of actions. It is only processed when somebody empties it. This way, the data of a tree node never changes in the middle of a tick, unless the node asks for it.

Usually, step 1 is enough and a tree node doesn't have to care about the inbox. Some nodes can't wait for the next cycle, though. For example, an action node whose `halt()` is called must know whether its goal was canceled before it returns. Such a node may empty the inbox itself, but only in step 2:

| Step | What happens to the inbox | May a tree node empty it? |
| :--- | :--- | :---: |
| **1. Empty the inbox** | The behavior executor empties it, for one interval at most | ❌ Already in progress |
| **2. Tick** | Nothing, unless a tree node empties it in `tick()` or `halt()` | ✅ |
| **3. Main loop** | Nothing, new messages wait for the next cycle | ❌ No tree node is running |

In code, the inbox is a `rclcpp::executors::SingleThreadedExecutor` and emptying it means spinning it. A tree node gets it with `context_.getWaitablesExecutor()`. Always spin it with a short timeout, because the whole cycle waits until `tick()` or `halt()` returns. Never spin it in a callback of a tree node: callbacks run while the inbox is being emptied.

::: warning Stay on the thread
Never empty the inbox or halt a tree node from a thread of your own. If two threads empty the inbox at the same time, `rclcpp` throws an exception (`already spinning`) that usually ends the whole process. If your node needs a thread, let the thread only set a flag, and react to it in `tick()`.
:::

::: tip AutoAPMS replaces some nodes of BehaviorTree.CPP
BehaviorTree.CPP's own `Timeout` breaks this rule, because it halts its child on a separate thread. `ReactiveSequence`, `ReactiveFallback`, `Parallel`, `WhileDoElse` and `Switch2` to `Switch6` stay on the thread, but they block it until a running child is halted. AutoAPMS replaces all of them with implementations that [halt without blocking](#halting). Names, ports and results are the same, and you don't have to register anything.

`Timeout` is only as precise as the tick interval.
:::

## Behavior Trees in Real-Time Systems

A real-time system must not only do the right thing, it must also do it in time. A behavior tree can be part of such a system if you know what it can guarantee, and if none of its nodes delays the [execution cycle](#execution-cycle).

### Boundaries

**The behavior executor doesn't give hard real-time guarantees.** It runs in an ordinary process that allocates memory while it is running, and the operating system may interrupt it at any time. There is no guaranteed upper limit for the duration of a cycle. Therefore, only use a behavior tree for tasks that tolerate a late cycle:

| Task | Belongs in | Reason |
| :--- | :--- | :--- |
| Deciding what to do next, sequences, reactions to events | Behavior tree | May be one cycle late |
| Control loops | [ros2_control](../integration/ros2-control.md) or an autopilot | Need a short and constant cycle |
| Long computations | A ROS 2 node of their own, started as an action | Would delay the cycle |
| Protective reactions, e.g. an emergency stop | A system that works without the executor | Must also work if the behavior tree hangs or crashes |

### Timing

The tree is ticked exactly once per cycle. This determines how fast it can be:

| Situation | Timing |
| :--- | :--- |
| A message arrives | The tree reacts in the next cycle, so it takes up to one [`tick_rate`](#configuration-parameters) interval and the duration of the cycle |
| A node calls a service or an action | At least one cycle, because the response is only read in the next one |
| A `Sequence` or `Fallback` has children that finish immediately | All of them run in the same tick, so their durations add up. `AsyncSequence` and `AsyncFallback` run one of them per tick |
| `Repeat`, `RetryUntilSuccessful` or `KeepRunningUntilFailure` has a child that finishes immediately | One repetition per cycle |
| A cycle takes longer than the interval | The missed cycles are dropped. The executor doesn't catch up on them |

### Requirements

1. **Never wait in a tick.** Start something, return `RUNNING`, and check for the result in the next tick. This also applies to callbacks of tree nodes and to everything else that runs in the main loop.
2. **Start and add behaviors before it matters.** Starting a behavior creates its tree and blocks the main loop until then: each node with a ROS 2 interface waits for its counterpart for up to `wait_timeout` (5 s by default). Adding a behavior with [`SetBehavior`](#setbehavior) also happens in the main loop, so [preload the library](#preloading-the-library) at startup instead.
3. **Use fixed names for topics, services and actions.** If a name comes from the blackboard, the node can only connect when it is ticked. Then, `wait_timeout` blocks the tick.
4. **Choose the interval deliberately.** It must be longer than the longest cycle and shorter than the reaction time you need. Measure the duration of the cycle on the computer of the robot and under full load.
5. **Limit every wait.** Set `request_timeout` in the [node manifest](./common-resources.md#behavior-tree-node-manifests), and use `Timeout` for everything that may take forever.
6. **Make the robot safe without the behavior tree.** Send a heartbeat from the main loop, and let another system intervene when it is missing. Use a separate timer for it. `onTick()` isn't suitable, because it isn't called while the tree is paused or being halted.
7. **Keep other work away from the executor.** Its main loop also executes all other callbacks of the node. Don't connect Groot2 during operation (`groot2_port: -1`), because a breakpoint stops the tick.

### Long-Running Tasks

Tasks like driving to a goal take many cycles, and they often have to be stopped early. Halting them can take long as well, for example if the robot has to come to a stop first. In AutoAPMS, this doesn't block the cycle if you use the right nodes. **We recommend these two decorators for all long-running tasks in real-time systems:**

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

::: warning The heartbeat goes on, even if the robot doesn't stop
If an action server doesn't respond, `halt()` blocks the main loop. A system that monitors it notices that the heartbeat is missing and can intervene. With `tryHalt()`, the heartbeat goes on, and only `request_timeout` limits how long the behavior tree waits. Afterwards, the tree continues, although the action might still be running. Set a short `request_timeout` for actions that move the robot.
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

## ROS 2 Interfaces

`TreeExecutorNode` offers two ROS 2 actions and three services for communicating with it. Custom executors offer the same interfaces, depending on the class they derive from and the [executor options](#executor-options).

### StartTreeExecutor

**Action Name:** `<node_name>/start`

**C++ Type:** `auto_apms_interfaces::action::StartTreeExecutor`

```cpp
#include "auto_apms_interfaces/action/start_tree_executor.hpp"
using StartTreeExecutor = auto_apms_interfaces::action::StartTreeExecutor;
```

**This action allows starting the execution of a specific behavior tree.**

In the request, the user formulates which behavior tree is to be executed by providing `build_request`, or sets `build_handler` to `library` to start a tree that was added before with [`SetBehavior`](#setbehavior). Optionally, `build_handler` may be specified to determine which build handler must be used to interpret `build_request` (If empty, the one that is currently loaded will be used). Depending on the implementation of the build handler, `entry_point` and `node_manifest` may be required for defining the entry point for execution and/or registering the corresponding behavior tree nodes.`build_request`, `entry_point` and `node_manifest` are passed to [`TreeBuildHandler::setBuildRequest`](https://autoapms.github.io/auto-apms/classauto__apms__behavior__tree_1_1TreeBuildHandler.html#ac4c4887fcd65b024a89445009cbe15b4).

Only a single `StartTreeExecutor` goal is allowed to be executed at a time.

#### Fields {#start-fields}

| Name | Type | Default | Description |
| :---: | :---: | :---: | :--- |
| **build_request** | `std::string` | "" | String that encodes information about which behavior tree to execute. It must be formatted in a suitable way so that the underlying build handler is able to interpret it correctly. The user must be aware of which format is accepted by which build handler and always create appropriate requests. Otherwise, the build handler may throw an error and the action goal will be rejected. If the build handler doesn't implement that level of validation, it's undefined behavior. Must be empty if `build_handler` is `library`. |
| **build_handler** | `std::string` | "" | Fully qualified class name of a registered behavior build handler plugin to be used for interpreting `build_request`. If empty, the one that is currently loaded by the executor will be used. Another build handler serves this goal only; the executor's `build_handler` parameter stays the same. May be `library` to start a tree from the [behavior library](#setbehavior) instead of building one. May also be `none` to build this goal's tree without a build handler (This requires derived executors to be able to build the behavior tree without relying on a build handler). |
| **entry_point** | `std::string` | "" | Single point of entry for execution. With `build_handler` set to `library`, it names the library tree to start (empty: the entry point of the last `SetBehavior` request). This field may be empty if the underlying build handler is able to determine the entry point only through `build_request`. Otherwise, the build handler may use this information appropriately when it is passed to `TreeBuildHandler::setBuildRequest`. The standard build handlers accept a tree name together with [initial blackboard values](../tutorial/deploying-behaviors.md#passing-initial-values-with-the-entry-point). |
| **node_manifest** | `std::string` | "" | User-defined node manifest (encoded) specifying how to register all of the behavior tree nodes required by `build_request`. This field may be empty if the underlying build handler is able to independently perform the node registration. Otherwise, the build handler may use this information appropriately when it is passed to `TreeBuildHandler::setBuildRequest`. |
| **attach** | `bool` | `true` | Flag for determining the execution mode. If `true` (attached mode), the action will attach to the execution routine, run for as long as it is alive and return a goal result encapsulating the final status of the executed behavior tree. If `false`, the action will return immediately after the execution has been started allowing the client to do work asynchronously while the behavior tree is being executed. |
| **clear_blackboard** | `bool` | `true` | Flag for determining whether to clear the executor's global behavior tree blackboard before starting the execution or not. If `true`, all entries from previous executions are removed. Set it to `false` to hand values over from one behavior to the next. |

### CommandTreeExecutor

**Action Name:** `<node_name>/cmd`

**C++ Type:** `auto_apms_interfaces::action::CommandTreeExecutor`

```cpp
#include "auto_apms_interfaces/action/command_tree_executor.hpp"
using CommandTreeExecutor = auto_apms_interfaces::action::CommandTreeExecutor;
```

**This action allows to send certain commands for controlling the execution routine.**

If the executor has been started in detached mode (`attach` = false), this action provides a possibility to still be able to control it. `TreeExecutorNode` implements a state machine that allows the user to resume, pause and stop the behavior tree execution dynamically. For starting it, the user must always use `StartTreeExecutor`. Sending an action goal that encapsulated a specific control command only works if the targeted executor is actually executing a tree. Otherwise, the goal request is rejected.

Halting the execution of a behavior tree works [without blocking the main loop](#halting). It may take several cycles until all nodes are halted.

::: warning
For `TreeExecutorNode` to be able to process `CommandTreeExecutor` action goals, all behavior tree nodes to be ticked must be implemented asynchronously. Make sure to read [this guide](https://www.behaviortree.dev/docs/guides/asynchronous_nodes/#asynchronous-vs-synchronous) if you don't know what it means to "synchronously" or "asynchronously" execute a behavior tree.
:::

#### Fields {#cmd-fields}

| Name | Type | Default | Description |
| :---: | :---: | :---: | :--- |
| **command** | `uint8_t` | 0 | Enumeration for the command to be sent to the executor. By default, `COMMAND_UNDEFINED` is assigned to this field, so the user must explicitly set the desired command or the request will be rejected. |

The possible enumeration are defined as constants in the action interface definition:

| Constant | Value | Description |
| :---: | :---: | :--- |
| `COMMAND_UNDEFINED` | 0 | Invalid command. Will always be rejected. |
| `COMMAND_RESUME` | 1 | Transition from the idle state entered using `COMMAND_PAUSE` or `COMMAND_HALT` to the running state. |
| `COMMAND_PAUSE` | 2 | Pause the execution. This keeps the executor busy but prevents the behavior tree from being ticked again after this command was accepted. |
| `COMMAND_HALT` | 3 | Halt the behavior tree. This stops the currently running behavior tree nodes, which may take several cycles. Afterwards, the executor is kept busy and the tree won't be ticked until `COMMAND_RESUME` is received. |
| `COMMAND_TERMINATE` | 4 | Halt the behavior tree and terminate the execution routine. If accepted, the executor halts all nodes and ultimately resets the execution routine. This enables the executor to accept new [`StartTreeExecutor`](#starttreeexecutor) goals. |

### Clearing the Blackboard

**Service Name:** `<node_name>/clear_blackboard`

**C++ Type:** `std_srvs::srv::Trigger`

Removes all entries from the executor's [global blackboard](#global-blackboard) and the corresponding `bb.*` parameters. The request is rejected unless the executor is idle. `ros2 behavior run --executor <executor> --clear-blackboard` uses this service.

### SetBehavior

**Service Name:** `<node_name>/set_behavior`

**C++ Type:** `auto_apms_interfaces::srv::SetBehavior`

```cpp
#include "auto_apms_interfaces/srv/set_behavior.hpp"
using SetBehavior = auto_apms_interfaces::srv::SetBehavior;
```

**This service adds behavior trees to the executor's behavior library without starting them.**

The executor keeps a library of trees. Each request builds trees with the build handler and merges them into the library, replacing trees with the same name. A later [`StartTreeExecutor`](#starttreeexecutor) goal with `build_handler` set to `library` starts one of them. Goals without this alias always use the build handler, even with an empty `build_request`.

```mermaid
sequenceDiagram
    participant C as Client
    participant E as Executor
    C->>E: SetBehavior (build_request, entry_point)
    E-->>C: success, message
    Note over E: trees stored in the behavior library
    C->>E: StartTreeExecutor (build_handler: library)
    Note over E: builds and ticks the library tree
```

Before it accepts a request, the executor checks the whole library: all nodes must be registered, every `SubTree` must refer to a tree in the library, and the entry point must name one of its trees. If a check fails, the library stays unchanged and `message` gives the reason. Trees may refer to trees added by earlier requests, so a library can be sent in parts. Requests are also accepted while a tree is executing; the running tree is not affected. Derived executors may reject a behavior for further reasons (see [Executor Classes](#executor-classes)).

#### Fields {#set-behavior-fields}

| Name | Type | Default | Description |
| :---: | :---: | :---: | :--- |
| **build_request** | `std::string` | ❌ | Build request for the trees to add, interpreted by the build handler as for `StartTreeExecutor`. |
| **build_handler** | `std::string` | "" | Build handler to use. If empty, the one that is currently loaded is used. Another one builds only this request, so the loaded build handler stays the same; this requires `allow_other_build_handlers`. |
| **entry_point** | `std::string` | "" | Entry point used when `StartTreeExecutor` gives none. If empty, the root tree of `build_request` becomes the entry point. [Initial blackboard values](../tutorial/deploying-behaviors.md#passing-initial-values-with-the-entry-point) in it are applied when the tree starts. |
| **node_manifest** | `std::string` | "" | Encoded node manifest for the nodes of `build_request`. |

The response holds `success` and `message`, which lists the added trees or says why they were rejected. Blackboard entries that the build handler writes while building are discarded; use the entry point or [global blackboard parameters](#global-blackboard) instead.

::: code-group

```bash [Terminal]
ros2 behavior set /<executor_name>/set_behavior <behavior>

# List the trees in the library
ros2 service call /<executor_name>/get_behavior_library auto_apms_interfaces/srv/GetBehaviorLibrary

# Start a tree from the library
ros2 behavior run --executor /<executor_name> --build-handler library --entry-point <TreeName>
```

```cpp [C++]
// Equivalent methods of GenericTreeExecutorNode
executor.setBehavior("<build_request>", "<TreeName>");
executor.getBehaviorLibrary().getAllTreeNames();
executor.startExecutionFromLibrary("<TreeName>");
```

:::

The service is enabled by default. Disable it with `enableSetBehaviorService(false)` or rename it with `setSetBehaviorServiceName(...)` in the [executor options](#executor-options).

#### Preloading the Library

The executor can fill its library at startup with installed [behaviors](./fundamentals.md#behavior-definition). List their resource identities in the `preload_behaviors` parameter. Each behavior is built with its own default build handler, so the build handler the executor loads stays the same. The entry point of the last behavior becomes the default entry point. If a behavior can't be added, the executor doesn't start.

After startup, trees are only added through `set_behavior`. List them with [`GetBehaviorLibrary`](#getbehaviorlibrary).

::: code-group

```bash [Terminal]
ros2 run auto_apms_behavior_tree tree_executor --ros-args \
  -p 'preload_behaviors:=["<category>/<package>::<alias>", "..."]'

ros2 behavior run --executor /tree_executor --build-handler library --entry-point <TreeName>
```

```cpp [C++]
// Default for the preload_behaviors parameter
TreeExecutorNodeOptions(ros_node_options).setDefaultPreloadBehaviors({"<category>/<package>::<alias>"});

// Or add a behavior later
executor.setBehavior(core::BehaviorResource("<category>/<package>::<alias>"));
```

:::

### GetBehaviorLibrary

**Service Name:** `<node_name>/get_behavior_library`

**C++ Type:** `auto_apms_interfaces::srv::GetBehaviorLibrary`

Lists the [behavior library](#setbehavior): `trees` holds the names of its trees and `entry_point` the tree that `StartTreeExecutor` starts when its goal gives none. The request is empty.

```bash
ros2 service call /<executor_name>/get_behavior_library auto_apms_interfaces/srv/GetBehaviorLibrary
```

The service is enabled by default. Disable it with `enableGetBehaviorLibraryService(false)` or rename it with `setGetBehaviorLibraryServiceName(...)` in the [executor options](#executor-options).

## Behavior Build Handler

AutoAPMS introduces the concept of so-called behavior build handlers which allows the user to write C++ algorithms for creating behavior trees according to certain rules. Typically, a behavior build handler is compatible with a specific behavior category. This association is usually made when [registering behaviors](../reference/cmake.md#register-behavior) in CMake. However, it is also possible to overrule the default configuration at runtime.

The base class for all build handlers is `TreeBuildHandler` and each implementation is defined by the following two virtual methods:

- [`TreeBuildHandler::setBuildRequest`](https://autoapms.github.io/auto-apms/classauto__apms__behavior__tree_1_1TreeBuildHandler.html#a4b3cefcf372323b226d61973207627d3)

    Callback for interpreting the build request. Depending on the provided arguments, the build handler should decide whether to accept the request or not. If it accepts it, it's common practice to cache this information for later use inside `buildTree`.

    By default (if this method is not overridden), all requests are accepted and the arguments of the build request are ignored. This typically means that the build handler is able to create the tree regardless of the user input.

- [`TreeBuildHandler::buildTree`](https://autoapms.github.io/auto-apms/classauto__apms__behavior__tree_1_1TreeBuildHandler.html#afbe6b3c853a2eabad3ff5c48fb50db3d)

    Callback for actually building the behavior tree. It is **imperative to override** this method. If `setBuildRequest` is overridden, this method is expected to refer to the information provided by the build request and create the tree accordingly. It's the user's responsibility to implement a sensible algorithm which might as well not use the build request to determine which tree is created.

When using AutoAPMS's behavior executor, **`setBuildRequest` is always invoked before `buildTree`** as expected. Which implementation the executor should use can be configured using the `build_handler` parameter. The user selects a build handler by passing the corresponding [resource identity](./common-resources.md#build-handler-identity).

This architecture offers great flexibility because it allows the user to not just define arbitrary build requests, but also arbitrary interpretation rules. The only limitation is that the build request must be serializable (i.e. representable by a string).

### Lifetime

A build handler is a small program for creating trees. Only the build handler selected with the `build_handler` parameter persists in the executor: it is loaded at startup or when the parameter changes, and it may offer build specific topics or services on the executor's node. Any other build handler, named in a `StartTreeExecutor` goal, a [`SetBehavior`](#setbehavior) request or `preload_behaviors`, is created shortly before the build and destroyed as soon as the tree is built.

::: warning Trees hold their own memory
A tree should contain all the memory it needs during execution and never refer to data or objects owned by a build handler, not even the persistent one. Pass information to the tree through the tree document (e.g. node ports) or the [global blackboard](#global-blackboard). To link the tree to memory outside of it, override the executor's `preBuild` or `postBuild` hooks (see [Executor Classes](#executor-classes)).
:::

::: tip Keep a build handler from startup
Set the `build_handler` parameter and set `allow_other_build_handlers` to `false`. The executor then loads the build handler at startup and never loads another one.
:::

## Global Blackboard

BehaviorTree.CPP allows behavior tree nodes to access the top level blackboard by prepending `@` to the respective entry name. This feature is known as the [global blackboard idiom](https://www.behaviortree.dev/docs/tutorial-advanced/tutorial_16_global_blackboard). We expose the global blackboard to the executor's [ROS 2 Parameters](https://docs.ros.org/en/jazzy/Concepts/Basic/About-Parameters.html) so that the user may manipulate entries of the global blackboard remotely.

Global blackboard parameter names must be formatted like `bb.<entry_name>`. The `bb` prefix indicates that the parameter refers to an entry of the global blackboard with name `<entry_name>`.

You may initialize global blackboard parameters as any other ROS 2 parameter when [deploying behaviors](../tutorial/deploying-behaviors.md). It's also possible to query/manipulate them while the executor is spinning. Here are some common use cases:

::: code-group

```bash [Terminal]
# Setter
ros2 param set "<executor_name>" "bb.<entry_name>" "<value>"

# Getter
ros2 param get "<executor_name>" "bb.<entry_name>"

# Set initial blackboard entry
ros2 run auto_apms_behavior_tree tree_executor --ros-args -p "bb.<entry_name>":="<value>"
```

```py [launch.py]
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="auto_apms_behavior_tree",
                executable="tree_executor",
                parameters=[{
                    "bb.<entry_name>": "<value>"  # Set initial blackboard entry
                }]
            )
        ]
    )
```

:::

::: warning Global doesn't mean system-wide!
With "global" we emphasize that this behavior tree blackboard is available to all subtrees and is not associated with only a single behavior tree. However, each `TreeExecutorNode` holds an independent global blackboard instance.
:::

## Scripting Enums

Similar to the global blackboard parameters, we also support [scripting enum](https://www.behaviortree.dev/docs/guides/scripting#c-example) parameters.

Scripting enum parameter names must be formatted like `enum.<enum_name>`. The `enum` prefix indicates that the parameter refers to a scripting enum with name `<enum_name>`.

In contrast to global blackboard parameters, **scripting enum parameters cannot be changed once the executor is running**. Once an enum was registered and the behavior tree was created, the underlying value must be constant. Here are some common use cases:

::: code-group

```bash [Terminal]
# May only be set for idle executors
ros2 param set "<executor_name>" "enum.<enum_name>" "<value>"

# A scripting enum's value can be retrieved even if the behavior tree is executing
ros2 param get "<executor_name>" "enum.<enum_name>"

# Set initial scripting enum
ros2 run auto_apms_behavior_tree tree_executor --ros-args -p "enum.<enum_name>":="<value>"
```

```py [launch.py]
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="auto_apms_behavior_tree",
                executable="tree_executor",
                parameters=[{
                    "enum.<enum_name>": "<value>"  # Set initial scripting enum
                }]
            )
        ]
    )
```

:::

## Configuration Parameters

Here is a list of all static parameters implemented by `TreeExecutorNode`.

By default, the following values apply:

```yaml
build_handler: auto_apms_behavior_tree::TreeFromResourceBuildHandler
tick_rate: 0.1
allow_other_build_handlers: true
allow_dynamic_scripting_enums: true
allow_dynamic_blackboard: true
build_handler_exclude_packages: '{}'
node_exclude_packages: '{}'
groot2_port: -1.0
state_change_logger: false
preload_behaviors: '{}'
```

| Parameter Name | Type | Description |
| :---: | :---: | :--- |
| **build_handler** | `string` | Fully qualified class name of the behavior build handler responsible for creating trees if not overridden by the `StartTreeExecutor` action goal. |
| **tick_rate** | `double` | Interval [s] at which the behavior tree is being ticked. |
| **allow_other_build_handlers** | `bool` (Read only) | Option whether to allow dynamic loading/unloading of behavior build handler plugins. |
| **allow_dynamic_scripting_enums** | `bool` | Option whether to allow dynamically changing scripting enum parameters. |
| **allow_dynamic_blackboard** | `bool` | Option whether to allow dynamically changing blackboard parameters. |
| **build_handler_exclude_packages** | `string_array` (Read only) | List of package names to exclude when searching for behavior build handler plugins. |
| **node_exclude_packages** | `string_array` (Read only) | List of package names to exclude when searching for behavior tree node plugins. |
| **groot2_port** | `int` | Server port for the Groot2 publisher. `-1` means that it won't be created. |
| **state_change_logger** | `bool` | Flag whether to allow the behavior tree state observer to write to rosout. |
| **preload_behaviors** | `string_array` (Read only) | Behavior resource identities to [preload into the behavior library](#preloading-the-library) at startup, in this order. |
