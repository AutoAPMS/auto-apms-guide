---
order: 0
sidebar: ros2behavior
---
# `ros2behavior` CLI Reference

We offer a powerful extension to the ROS 2 command line interface (CLI) by introducing the `ros2 behavior` verb, an ideal supplement to the functionality described by this user guide. It introduces convenient tab completion and allows for quick introspection of installed AutoAPMS resources. It is the recommended way of interacting with everything behavior-related in the workspace.

To install this extension, make sure to build the `auto_apms_ros2behavior` package and source the workspace. Afterwards, you may run

```bash
ros2 behavior -h
```

## **`ros2 behavior`**

This is the entry point for all subcommands.

**Usage:**

```bash
ros2 behavior <subcommand> [arguments] [options]
```

**Subcommands:**

- [`list`](#ros2-behavior-list) - List all available behavior resources
- [`show`](#ros2-behavior-show) - Show the content of a behavior resource
- [`run`](#ros2-behavior-run) - Execute a behavior locally or with a running executor
- [`send`](#ros2-behavior-send) - Send a behavior to a running executor (deprecated, use `run --executor`)
- [`set`](#ros2-behavior-set) - Add a behavior to the behavior library of a running executor
- [`node`](#ros2-behavior-node) - Subcommand for behavior tree node operations

### **`ros2 behavior list`**

List all available behavior resources in the system.

**Usage:**

```bash
ros2 behavior list [options]
```

**Options:**

| Option | Description |
|---|---|
| `-c, --categories [CATEGORIES ...]` | List behavior resources in specified categories. If no category is given, all resources are listed. |
| `--include-internal` | Include behaviors marked as internal (flag). |

**Examples:**

```bash
# List all available behaviors
ros2 behavior list

# List behaviors in specific categories
ros2 behavior list -c tree mission
```

**Output:**
Behaviors are grouped by category and displayed hierarchically:

```text
mission/
  - navigation::explore
tree/
  - navigation::goto_waypoint::Main
  - navigation::follow_path::Main
```

---

### **`ros2 behavior show`**

Display the content/build request of a specific behavior resource.

**Usage:**

```bash
ros2 behavior show <behavior>
```

**Arguments:**

- `behavior` - Identity string of the behavior resource to show

**Examples:**

```bash
# Show a specific behavior
ros2 behavior show navigation::goto_waypoint::Main
```

**Output:**
Displays the build request content for the specified behavior resource.

---

### **`ros2 behavior run`**

Execute a behavior. By default, the command starts a new executor node for it. With `--executor` or `--start-action`, a running executor executes the behavior instead.

**Usage:**

```bash
ros2 behavior run [behavior] [options]
```

**Arguments:**

- `behavior` - Identity string of the behavior resource to execute (optional)

**Options:**

| Option | Description |
|---|---|
| `--build-request <string>` | Build request to pass to the build handler (overrides build request associated with `behavior` if given). |
| `--build-handler <namespace>::<class_name>` | Build handler to use (overrides build handler associated with `behavior` if given). A running executor uses it for this behavior only. Use `library` to start a tree that was added with [`ros2 behavior set`](#ros2-behavior-set); `--entry-point` then names the tree. |
| `--entry-point <string>` | Entry point to pass to the build handler (overrides entry point associated with `behavior` if given). |
| `--node-manifest <string>` | Node manifest resource to pass to the build handler (overrides node manifest associated with `behavior` if given). |
| `--blackboard [key:=value ...]` | Blackboard variables to pass to the behavior tree. |
| `--tick-rate <float>` | Tick rate for the behavior tree in seconds. |
| `--groot2-port <int>` | Port for Groot2 visualization (disabled by default). |
| `--groot2-address <string>` | Address Groot2 can connect to (default: `127.0.0.1`, which only allows Groot2 on the same machine). Use `"*"` to allow all others, but note that the connection isn't protected. |
| `--state-change-logger` | Enable the state change logger (flag). |
| `--logging <level>` | Set logger level (debug, info, warn, error, fatal). |
| `-n`, `--namespace <string>` | ROS 2 namespace of the executor node. Relative names used by the behavior, e.g. topics and action servers, resolve against it. |
| `--node-name <string>` | Name of the executor node (default: `run_behavior`). |
| `-e`, `--executor <string>` | Name of a running executor node. The command sets its parameters according to `--blackboard`, `--tick-rate`, `--groot2-port`, `--groot2-address`, `--state-change-logger` and `--logging` (unset options keep the current values) and sends the behavior to its `<executor>/start` action. |
| `--start-action <string>` | `StartTreeExecutor` action of a running executor (default with `--executor`: `<executor>/start`). Without `--executor`, no parameters are set, e.g. for executors that don't offer them. |
| `--clear-blackboard` | Clear the blackboard of the running executor before execution (requires `--executor`). |

`--namespace` and `--node-name` only apply to a new executor, `--executor` and `--start-action` only to a running one.

**Examples:**

```bash
# Run a behavior with default settings
ros2 behavior run navigation::explore

# Run with custom blackboard variables
ros2 behavior run navigation::explore --blackboard target_x:=10.0 target_y:=5.0

# Run a dynamic request without predefined behavior
ros2 behavior run --build-request "custom_request" --build-handler custom_namespace::CustomBuildHandler

# Run the same behavior for a second robot
ros2 behavior run navigation::explore --namespace robot2 --node-name explore_executor

# Run a behavior with a running executor
ros2 behavior run navigation::explore --executor /my_executor --blackboard target_x:=10.0

# Start a tree from the behavior library of a running executor
ros2 behavior run --executor /my_executor --build-handler library --entry-point Explore

# Use a custom executor whose node offers none of the standard parameters
ros2 behavior run navigation::explore --start-action /my_robot/run_mission
```

---

### **`ros2 behavior send`**

::: warning Deprecated
Use [`ros2 behavior run --executor`](#ros2-behavior-run) instead. `send` still works but prints a warning.
:::

Send a behavior tree to a running executor and start execution.

**Usage:**

```bash
ros2 behavior send <action_name> [behavior] [options]
```

**Arguments:**

- `action_name` - Name of the `StartTreeExecutor` action to send the behavior to, e.g. `/my_executor/start`. Tab completion lists all such actions that are currently available.
- `behavior` - Identity string of the behavior resource to execute (optional)

**Options:**

| Option | Description |
|---|---|
| `--build-request <string>` | Build request to pass to the build handler (overrides build request associated with `behavior` if given). |
| `--build-handler <namespace>::<class_name>` | Build handler to load (overrides build handler associated with `behavior` if given). Use `library` to start a tree that was added with [`ros2 behavior set`](#ros2-behavior-set); `--entry-point` then names the tree. |
| `--entry-point <string>` | Entry point to pass to the build handler (overrides entry point associated with `behavior` if given). |
| `--node-manifest <string>` | Node manifest resource to pass to the build handler (overrides node manifest associated with `behavior` if given). |
| `-e`, `--executor <string>` | Name of the executor node. The command uses it to apply `--blackboard`, `--tick-rate`, `--groot2-port`, `--groot2-address`, `--state-change-logger` and `--logging` as parameters of that node before sending the goal. If omitted, the name is guessed from `action_name`. Pass an empty string to skip this step, e.g. for executors that don't offer these parameters. |
| `--blackboard [key:=value ...]` | Blackboard variables to pass to the behavior tree. |
| `--clear-blackboard` | Explicitly clean the blackboard before execution (flag). |
| `--tick-rate <float>` | Tick rate for the behavior tree in seconds (keeps current if omitted). |
| `--groot2-port <int>` | Port for Groot2 visualization (keeps current if omitted). |
| `--groot2-address <string>` | Address Groot2 can connect to (keeps current if omitted). Use `"*"` to allow all other machines, but note that the connection isn't protected. |
| `--state-change-logger <true/false>` | Enable/disable state change logger (keeps current if omitted). |
| `--logging <level>` | Set logger level (keeps current if omitted). |

**Examples:**

```bash
# Send behavior to executor
ros2 behavior send /my_executor/start navigation::explore

# Send with blackboard variables
ros2 behavior send /my_executor/start navigation::explore --blackboard target_x:=10.0 target_y:=5.0

# Send a dynamic request without predefined behavior
ros2 behavior send /my_executor/start --build-request "custom_request" --build-handler custom_namespace::CustomBuildHandler

# Send to a custom executor whose node offers none of the standard parameters
ros2 behavior send /my_robot/run_mission navigation::explore --executor ""
```

---

### **`ros2 behavior set`**

Add a behavior to the [behavior library](../concept/behavior-executor.md#setbehavior) of a running executor without starting it. Trees with the same names are replaced. Start them later with `ros2 behavior run --executor <executor> --build-handler library --entry-point <TreeName>`.

**Usage:**

```bash
ros2 behavior set <service_name> [behavior] [options]
```

**Arguments:**

- `service_name` - Name of the `SetBehavior` service, e.g. `/my_executor/set_behavior`. Tab completion lists all such services that are currently available.
- `behavior` - Identity string of the behavior resource to add (optional)

**Options:**

| Option | Description |
|---|---|
| `--build-request <string>` | Build request to pass to the build handler (overrides build request associated with `behavior` if given). |
| `--build-handler <namespace>::<class_name>` | Build handler to use (overrides build handler associated with `behavior` if given). |
| `--entry-point <string>` | Entry point used when the library is started without one (overrides entry point associated with `behavior` if given). |
| `--node-manifest <string>` | Node manifest resource for the nodes of the behavior (overrides node manifest associated with `behavior` if given). |

The command prints the added trees, or the reason the executor rejected them and exits with code 1.

**Examples:**

```bash
# Add a behavior and start it later
ros2 behavior set /my_executor/set_behavior navigation::explore
ros2 behavior run --executor /my_executor --build-handler library --entry-point Explore
```

---

## **`ros2 behavior node`**

Subcommand for behavior tree node-related operations. Contains several subcommands itself.

**Usage:**

```bash
ros2 behavior node <subcommand> [options]
```

**Subcommands:**

- [`plugins`](#ros2-behavior-node-plugins) - List all available behavior tree node plugins
- [`manifest`](#ros2-behavior-node-manifest) - Inspect registered behavior tree node manifests
- [`model`](#ros2-behavior-node-model) - Inspect behavior tree node models
- [`call`](#ros2-behavior-node-call) - Execute a single behavior tree node locally

### **`ros2 behavior node plugins`**

List all available behavior tree node plugins grouped by package.

**Usage:**

```bash
ros2 behavior node plugins
```

**Examples:**

```bash
ros2 behavior node plugins
```

**Output:**

```text
Package: auto_apms_behavior_tree
  - ActionNode
  - ConditionNode
  - DecoratorNode
Package: my_custom_package
  - CustomActionNode
  - CustomConditionNode
```

### **`ros2 behavior node manifest`**

Inspect registered behavior tree node manifests and their registered nodes.

**Usage:**

```bash
ros2 behavior node manifest [identity] [node_name]
```

**Arguments:**

- `identity` - Identity string of a node manifest to inspect (optional)
- `node_name` - Registration name for a specific node from the manifest (optional)

**Examples:**

```bash
# List all manifests and their nodes
ros2 behavior node manifest

# Show nodes in a specific manifest
ros2 behavior node manifest navigation::behavior_tree_nodes

# Show details for a specific node
ros2 behavior node manifest navigation::behavior_tree_nodes GeneratePath
```

**Output:**

- Without arguments: Lists all manifests and their registered nodes
- With identity: Shows all nodes in that manifest
- With both: Shows YAML configuration for the specific node

### **`ros2 behavior node model`**

Inspect behavior tree node models, showing node types, ports, and detailed information.

**Usage:**

```bash
ros2 behavior node model <manifest> [node_name]
```

**Arguments:**

- `manifest` - Identity string of a node manifest
- `node_name` - Registration name for a specific node (optional)

**Examples:**

```bash
# Show overview of all nodes in a manifest
ros2 behavior node model navigation::behavior_tree_nodes

# Show detailed information for a specific node
ros2 behavior node model navigation::behavior_tree_nodes GeneratePath
```

**Output:**

- Without node_name: Shows grouped overview of all nodes by type
- With node_name: Shows detailed information including ports, descriptions, and defaults

### **`ros2 behavior node call`**

Execute a single behavior tree node locally.

**Usage:**

```bash
ros2 behavior node call <manifest> <node_name> [port_values...] [options]
```

**Arguments:**

- `manifest` - Identity string of the node manifest
- `node_name` - Registration name of the node to call
- `port_values` - Port values in `port:=value` format

**Options:**

| Option | Description |
|---|---|
| `--logging <level>` | Set logger level for the executor node. |
| `-n`, `--namespace <string>` | ROS 2 namespace of the executor node, e.g. to reach the topics and services of a namespaced robot. |

**Examples:**

```bash
# Call a node with port values
ros2 behavior node call navigation::behavior_tree_nodes GeneratePath target_x:=10.0 target_y:=5.0

# Call with debug logging
ros2 behavior node call navigation::behavior_tree_nodes GeneratePath target_x:=10.0 --logging debug
```
