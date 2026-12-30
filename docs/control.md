English · [한국어](control_KO.md)

# control — hardware control layer (ros2_control equivalent)

> **In one line**: a scaled-down ros2_control made of `Control`, which exposes a piece of hardware as **named values (state/command interfaces)**; **controllers (`Controller`)**, which read and write those values every cycle; and **`ControllerManagerNode` / `DeviceManager`**, which connect the two and manage lifecycle, conflicts and timing.

## When to use

- When **attaching real devices to SRF**, such as motor boards, arms or wheels — implement a single `Control` and you get the joint state broadcaster, trajectory execution, differential drive and manual command controllers as-is.
- When the same joints must **switch between trajectory execution (JTC) and manual control (forward)** (`switch_controller`).

Parts, threads and the course of one cycle and one trajectory: [architecture](architecture.md).

## Components at a glance

| Name | What it does | Docs |
|---|---|---|
| `Control` | Hardware adapter — exports interfaces, `read()` · `write()` | This document |
| `DeviceManager` | Real-time loop that runs several `Control`s, **each with its own read/write period** (+ control hook) | This document |
| `ControllerManagerNode` | Node. Loads, configures, activates and switches controllers; `update()` loop; 5 services | This document |
| `JointStateBroadcaster` | position (+velocity, effort) state → `joint_states` | [joint_state_broadcaster.md](joint_state_broadcaster.md) |
| `JointTrajectoryController` | `FollowJointTrajectory` action → interpolated position commands | [`joint_trajectory_controller.hpp`](../include/srf_control/controllers/joint_trajectory_controller.hpp) |
| `ForwardCommandController` | `JointState` topic → position commands as-is | [`forward_command_controller.hpp`](../include/srf_control/controllers/forward_command_controller.hpp) |
| `DiffDriveController` | `cmd_vel` → wheel velocity commands, wheel positions → `odom` | [`diff_drive_controller.hpp`](../include/srf_control/controllers/diff_drive_controller.hpp) |

## Overview

```mermaid
flowchart LR
  subgraph HW["Control (hardware adapter, implemented by the project)"]
    SI["state interfaces<br/>joint1/position<br/>wheel_left_joint/position …"]
    CI["command interfaces<br/>joint1/position<br/>wheel_left_joint/velocity …"]
  end
  subgraph CM["ControllerManagerNode (node)"]
    JSB["joint_state_broadcaster"]
    JTC["joint_trajectory_controller"]
    FWD["arm_command_controller<br/>(forward, usually inactive)"]
    DD["diff_drive_controller"]
  end
  SI --> JSB -- "joint_states" --> OUT1["move_group · robot_state_publisher"]
  SI --> JTC
  SI --> DD -- "odom" --> OUT2["ekf"]
  MV["move_group"] -- "follow_joint_trajectory" --> JTC
  TEL["Viewer sliders"] -- "arm_joint_command" --> FWD
  NAV["nav2 → … → cmd_vel"] --> DD
  JTC --> CI
  FWD --> CI
  DD --> CI
```

With `StateInterface` and `CommandInterface`, **the hardware and the controllers share the same object** through a `shared_ptr`. Values are `std::atomic<double>`, so the hardware loop and the controllers can read and write from different threads safely. Names follow the `<joint>/<kind>` convention (`position`, `velocity`, `effort`).

## Control — hardware adapter

```cpp
class Control : public Device {                          // srf_engine::device
  virtual bool start();                                  // Device: false = could not switch it on
  virtual void stop();
  virtual bool read(double time, double period) = 0;     // device → state
  virtual bool write(double time, double period) = 0;    // command → device
  virtual std::vector<std::shared_ptr<StateInterface>>   export_state_interfaces() = 0;
  virtual std::vector<std::shared_ptr<CommandInterface>> export_command_interfaces() = 0;
};
```

`Control` is in `srf_engine::device` of srf-engine. A device that is only read is a `Sensor`; `Device` is the parent of both. srf-control ships no default `Control`: the project or a driver repository writes it (an OpenCR board, a simulator …), and `srf_engine::hardware::Hardware` starts and stops the physical connection.

## Two execution modes

```mermaid
flowchart TB
  subgraph A["① ControllerManagerNode owns the hardware"]
    direction LR
    A1["created from ControlRegistry<br/>via hardware.plugin"] --> A2["start()<br/>one read"]
    A2 --> A3["timer 1/update_rate:<br/>read → update active controllers → write"]
  end
  subgraph B["② DeviceManager runs the hardware (real-robot app)"]
    direction LR
    B1["context.devices().add(control, name,<br/>read_period, write_period)"] --> B2["set_control_hook(<br/>cm.update(time, period), period)"]
    B2 --> B3["dedicated thread (steady clock):<br/>due reads → hook → due writes"]
    B4["ControllerManagerNode(…, Control&)<br/>no timer, only update(time, period)"] -.-> B2
  end
```

| | ① Owned mode | ② External mode |
|---|---|---|
| Constructor | `ControllerManagerNode(ctx, name, params, ControlRegistry, controllers)` | `ControllerManagerNode(ctx, name, params, Control&, controllers)` |
| Hardware lifecycle | ControllerManagerNode calls `start()` · (on destruction) `stop()` | DeviceManager, in `start()` · `stop()` |
| read / write period | Shared, from a single `update_rate` | Per Control (`write_period=0` means no write) |
| Controller update | Same timer | DeviceManager hook calls `update(time, period)` |
| `hardware.plugin` | **Required** (throws if empty) | Not used |

### DeviceManager

Each `Context` has one: `context.devices()`. A driver node adds its `Sensor` and `Control` when it is created and removes them when it is destroyed, so an app only creates the nodes and calls `start()` once (see e.g. [opencr-srf](https://github.com/dooboostore-robotics/opencr-srf)).

**Order**: `start()` after all nodes are created; when shutting down, `stop()` first, before the nodes and devices go.

Sensors and controls have a loop each, so a slow sensor does not delay the control. With simulated time there are no threads: both run in the thread that advances the time, sensors first, right after each step, at the same simulated moments at any speed.

| Function | Description |
|---|---|
| `add(control, name, read_period, write_period)` · `add(sensor, name, period)` | Any time. If already running, calls `start()` right away. Returns `false` on an empty or duplicate name, a read period ≤ 0, `write_period < 0` or a `Control` whose `start()` fails |
| `remove(name)` | Any time. If running, calls `stop()` first. The owner removes a device before destroying it |
| `set_control_hook(hook, period)` | Calls `hook(time, period)` every `period`, between read and write. Call it before `start()`: once started, or with `period ≤ 0`, the call does nothing |
| `start(run_loop = true)` | Starts every device and the loops. Returns `false` if already running, or if a `Control` fails (the ones already started are stopped again). A sensor that does not start is logged and the rest goes on |
| `poll(time)` | Runs one iteration (for tests with `run_loop=false`). Returns the failure count |
| `stop()` | Stops the control loop, then the sensor loop, and the devices in reverse order |
| `sensor_counts()` · `control_counts()` | `missed` (deadlines), `read_failures`, `write_failures`, `hook_failures`. The result of the last `read()` is `Device::read_ok()`, which controllers can ask (`context().hardware`) |

When a deadline is missed, it does not run the backlog in a burst; the next deadline is set to "now + period".

## ControllerManagerNode

### Controller lifecycle

```mermaid
stateDiagram-v2
  [*] --> Unconfigured: load_controller<br/>(registry.create + on_init)
  Unconfigured --> Inactive: configure_controller<br/>(on_configure)
  Inactive --> Active: switch_controller start<br/>(conflict check → on_activate)
  Active --> Inactive: switch_controller stop<br/>(on_deactivate)
  Inactive --> Finalized: node destroyed (on_cleanup)
  Active --> Finalized: node destroyed (on_deactivate → on_cleanup)
  Unconfigured --> Finalized: node destroyed (on_cleanup)
```

The constructor runs **load → configure** for each name in `controller_plugins`, then activates all controllers with `<name>.auto_activate` (default `true`) in one `switch_controller(start, {}, strict)`. If load or configure fails, the constructor throws; if an activation fails, it only logs a warning.

### Command interface claims

```mermaid
flowchart LR
  S["start request: arm_command_controller"] --> Q{"Is any of its command_interface_names()<br/>used by another Active controller?"}
  Q -- yes --> N["activation fails (error log)"]
  Q -- no --> Y["on_activate → Active"]
```

JTC and the forward controller both use `joint1/position`, so they cannot be active at the same time. To switch, send **stop and start together in one request** (stop is processed first). Controllers that use no commands, like JSB, can always be activated.

### Update loop

Only Active controllers receive `update(time, period)`. `time` is the node clock `now()` (in external mode the `time` passed by the hook is ignored and `now()` is read again — so the same time base as `cmd_vel` reception times is used).

### Services

The messages are in srf-engine (`srf_engine::msgs::controller_manager_msgs`, `srf_engine/msgs/controller_manager_msgs.hpp`), so a program that only calls them (a viewer) does not need srf-control.

| Name | Request | Response |
|---|---|---|
| `<node>/list_controllers` | (none) | `name[]`, `type[]`, `state[]` (`unconfigured` · `inactive` · `active` · `finalized`) |
| `<node>/list_controller_types` | (none) | `types[]`, `base_classes[]` (all `controller_interface::ControllerInterface`) |
| `<node>/load_controller` | `name` | `ok`, `message` (`"loaded"` / `"load failed"`) |
| `<node>/configure_controller` | `name` | `ok`, `message` |
| `<node>/switch_controller` | `start_controllers[]`, `stop_controllers[]`, `strictness` (0 = best effort, 1 = strict), `start_asap`, `timeout` | `ok`, `message` (`"switched"` / `"switch failed"`) |

- strict (≠0): an unknown name or a failed activation returns **`false` immediately**. Stops and starts already processed are not rolled back.
- best effort (0): unknown stops are skipped, the rest continues even if a start fails, and `ok=false` if anything failed.
- `start_asap` and `timeout` are ignored.
- From C++ you can call `load_controller()`, `configure_controller()`, `switch_controller(start, stop, strictness=1)`, `state_of(name)` (`Finalized` if missing), `controller_names()`, `state_interfaces()` and `command_interfaces()` directly.

### Parameters

| Name | Type | Default | Validation | Description |
|---|---|---|---|---|
| `update_rate` | double | `50.0` | > 0 | Loop rate in owned mode (Hz); controller `period` = 1/value. Changing it at run time restarts the timer at the new rate. Not used in external mode |
| `hardware.plugin` (ro) | string | `""` | Required in owned mode | Name registered in `ControlRegistry` |
| `controller_plugins` (ro) | string[] | `[]` | | List of controller **names** to load at startup |
| `<name>.type` (ro) | string | (required) | Must be in the registry | Type string from the table below |
| `<name>.auto_activate` (ro) | bool | `true` | | Whether to activate at startup |
| `<name>.*` | | | | Per-controller parameters (see their docs) |

### Built-in controllers (`builtin_controllers()`)

| `<name>.type` | Class | Claimed commands |
|---|---|---|
| `joint_state_broadcaster/JointStateBroadcaster` | `JointStateBroadcaster` | none |
| `joint_trajectory_controller/JointTrajectoryController` | `JointTrajectoryController` | `<joint>/position` for each joint |
| `forward_command_controller/ForwardCommandController` | `ForwardCommandController` | `<joint>/position` for each joint |
| `diff_drive_controller/DiffDriveController` | `DiffDriveController` | `<left>/velocity`, `<right>/velocity` |

### Controller parameters

All names are prefixed with the controller name (`<name>.`). (ro) = read-only after start.

**DiffDriveController**

| Name | Default | Description |
|---|---|---|
| `left_wheel`, `right_wheel` (ro) | `wheel_left_joint`, `wheel_right_joint` | Wheel joints (`position` state, `velocity` command) |
| `cmd_vel_topic` (ro) | `cmd_vel` | Velocity command |
| `odom_topic`, `odom_frame`, `base_frame` | `odom`, `odom`, `base_footprint` | Published odometry |
| `wheel_separation`, `wheel_radius` | `0.288`, `0.033` (m, > 0) | Geometry |
| `command_timeout` | `0.5` (s, > 0) | Older commands are treated as zero velocity |
| `jump_threshold` | `1.0` (rad, > 0) | A larger wheel position change in one cycle is not integrated |
| `odom_publish_rate` | `20.0` (Hz, > 0) | |
| `enable_odom` | `true` | Publish `odom_topic`; can be switched at run time |
| `publish_tf` | `false` | Also publish `odom` → base TF; can be switched at run time |
| `pose_covariance_diagonal`, `twist_covariance_diagonal` | `[0.001, 0.001, 1e6, 1e6, 1e6, 0.01]` | 6 non-negative values. While the wheels stand still, x, y and yaw of the twist are published as `1e-6` |

The published velocity is the distance since the wheel positions last changed divided by the time since then, so wheel positions that arrive less often than the control cycle do not make it jump. After 0.3 s without a change it is zero.

**JointTrajectoryController**

An app can derive from it, register its class under `joint_trajectory_controller/JointTrajectoryController` in the `ControllerRegistry` and give that registry to `ControllerManagerNode`:

| Virtual function | Default | Description |
|---|---|---|
| `refusal(goal, start)` | `""` | Why this goal must not run. A reason ends it as aborted with `INVALID_TRAJECTORY`. `start`: where the goal leaves the path that the arm is on now (order of `joints`); empty when the arm stands. `goal` is without the points that are over, its times counted from the moment it begins. Asked again with another `start` when it took too long |
| `stopped()` | `""` | Why the arm cannot follow now (E-STOP, no torque). Asked all the time while a goal runs, and before and after `refusal()`. Called from several threads, one of them the control loop: keep it short. A reason ends the goal as aborted with `INVALID_GOAL`, and the arm holds. Without it that goal ends as `SUCCESSFUL` when its time is over |
| `held(measured)` | `measured` | Where to stand when the arm stops, and where a trajectory starts from. For motors that hang below their target |
| `newest_only()` | `false` | A new goal takes the place of the running one, as in ros2_controllers |
| `needs_sender()` | `false` | The goal is canceled when the App that sent it is gone |

| Name | Default | Description |
|---|---|---|
| `joints` (ro) | `[]` (required) | Controlled joints |
| `action_name` (ro) | `follow_joint_trajectory` | Without a `/`, prefixed with `<name>/` |
| `state_topic` | `<name>/state` | Desired / actual / error, about 10 Hz |
| `command_topic` (ro) | `""` | If set, commands are published there as `JointState` (`QOS_COMMAND`) and no command interface is claimed, e.g. to feed a ForwardCommandController |
| `goal_time_tolerance` | `0.5` (s, ≥ 0) | Extra time after the trajectory before it counts as finished |
| `max_stamp_ahead` | `3.0` (s, ≥ 0) | A goal whose `header.stamp` is further in the future is refused. Ours, not in ros2_controllers: a wrong clock would leave the arm waiting |
| `enable_state` | `true` | Publish `state_topic`; can be switched at run time |
| `enable_command` | `true` | Publish `command_topic`; can be switched at run time. Only declared when `command_topic` is set |

- Positions are interpolated linearly between the points. When the first point is later than 0 s, the arm goes from where it is to that point in that time. A first point at 0 s is commanded at once, so it must be the current position.
- `header.stamp` of the trajectory is when it begins, in the clock of the App with the controller, as in ros2_controllers. 0: now. Later: the path before goes on until then (an arm that stands goes on standing) and the new one takes over at that time, so a goal that is sent early begins on time however long `refusal()` looks. In the past: the points that are over are skipped and the arm goes straight to the first one left; when it would have to go more than 1.5 times as fast there as that part of the trajectory asks, the goal came too late and is refused. All of them over: refused. More than `max_stamp_ahead` in the future: refused. Each with `INVALID_TRAJECTORY`; ros2_controllers has neither the limit nor the "too late". The goal is looked at when it comes, not again when it begins. While it waits, a newer goal, a cancel and `stopped()` win as always. A goal that is replaced ends as canceled when the new one is accepted, although the arm goes on along it until then. With `command_topic` leave the stamp at 0: what the topic feeds has a time limit of its own.
- A goal is refused while the controller is not active. An empty trajectory, a missing joint, a wrong number of positions or a time that goes back ends with `INVALID_TRAJECTORY`.
- **Arrival is not checked**: the action ends with `SUCCESSFUL` when the duration plus the parameter `goal_time_tolerance` has passed. `path_tolerance`, `goal_tolerance` and `goal_time_tolerance` in the goal are not used.
- Goals run one after another: a new goal waits until the running one has ended. Cancel the running one first to replace it. With `newest_only()` the running goal goes on while `refusal()` looks at the new one. Accepted: the new one takes over without a stop, 0.03 s after the look began (later when the look takes longer), exactly where `start` was, and the one before ends as canceled with `INVALID_GOAL` (ros2_controllers: the same code, status aborted). Refused: the running one goes on to its end, as in ros2_controllers. So an App that sends long paths has to cancel by itself when a new one is refused, and "send the pose of now as a new goal" is no way to stop: that goal can be refused too. Cancel instead. What has changed around the arm since a path was accepted (a person, a table, the things on a belt) is not looked at again for that path. Of goals that come close together the last one received always wins. Canceling the goal under the look, an E-STOP or any other `stopped()`, a lost hardware or a deactivation during the look stops the arm, and the new one does not run, also when the cause is over before the look ends. When only the running goal is canceled, or its sender is gone, the arm holds, and the new one, if accepted, starts from where the arm stands. A goal that still waits for its look and is canceled just does not run: the arm goes on with the path it has.
- Cancel: the arm holds the position it has at that moment (`held()`).
- When the App that sent the goal is gone, the goal goes on to its end. With `needs_sender()` it is canceled.
- Deactivated (`switch_controller` stop) with goals running or waiting: they end as canceled with `INVALID_GOAL`. ros2_controllers gives the same code, but the status aborted.
- Before the first `read()` that returns `true`, the pose is unknown: the controller commands nothing and refuses goals. Then it holds the pose it reads.
- Hardware lost (`read()` returns `false`, e.g. the cable is out): the running and the waiting goals end the same way, and new ones are refused. When the hardware is back, the controller holds the position the arm has then and takes new goals at once; the old trajectory is not resumed. ros2_control deactivates the controllers instead, until someone activates them again. The other controllers here keep running: `DiffDriveController` follows the next `cmd_vel`.

**ForwardCommandController**

| Name | Default | Description |
|---|---|---|
| `joints` (ro) | `[]` (required) | Commanded joints |
| `command_topic` (ro) | `arm_joint_command` | `JointState`; matched by `name`, or by order when `name` is empty |

A message updates only the joints it contains; the others keep their last command. A joint that has had no command since activation is not written (a 4-joint arm command does not move the gripper to 0).

## Usage examples

### ① Owned mode (tests · simulator)

```cpp
#include "srf_control/nodes/controller_manager_node.hpp"

srf_engine::device::ControlRegistry hardware;
hardware.add("my_robot/ArmSystem", [] { return std::make_unique<ArmSystem>(); });

srf_control::ControllerManagerNode manager(
    context, "controller_manager",
    {{"update_rate", 50.0},
     {"hardware.plugin", std::string("my_robot/ArmSystem")},
     {"controller_plugins", std::vector<std::string>{"joint_state_broadcaster", "joint_trajectory_controller",
                                                     "arm_command_controller"}},
     {"joint_state_broadcaster.type", std::string("joint_state_broadcaster/JointStateBroadcaster")},
     {"joint_trajectory_controller.type", std::string("joint_trajectory_controller/JointTrajectoryController")},
     {"joint_trajectory_controller.joints", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}},
     {"arm_command_controller.type", std::string("forward_command_controller/ForwardCommandController")},
     {"arm_command_controller.joints", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}},
     {"arm_command_controller.auto_activate", false}},
    hardware);

// Switch to manual control
(void)manager.switch_controller({"arm_command_controller"}, {"joint_trajectory_controller"});
```

### ② External mode (real-robot app, same approach as the `recycling-ws` engine (srf-examples))

```cpp
#include "srf_engine/device/device_manager.hpp"

auto cm = std::make_unique<srf_control::ControllerManagerNode>(
    context, "controller_manager", controller_params, *opencr_control);   // Control&

// a driver node (e.g. opencr_srf::OpenCrNode) has already added opencr_control to controls
context.devices().set_control_hook([&](double t, double p) { cm->update(t, p); }, /*period*/ 0.01);
(void)context.devices().start();
// …
context.devices().stop();   // first, before the nodes and devices go
```

### Writing your own Control

```cpp
#include "srf_engine/device/control.hpp"

class ArmSystem final : public srf_engine::device::Control {
 public:
  ArmSystem() {
    for (const char* j : {"joint1", "joint2", "joint3", "joint4"}) {
      state_.push_back(std::make_shared<srf_engine::device::StateInterface>(std::string(j) + "/position"));
      command_.push_back(std::make_shared<srf_engine::device::CommandInterface>(std::string(j) + "/position"));
    }
  }
  std::vector<std::shared_ptr<srf_engine::device::StateInterface>> export_state_interfaces() override { return state_; }
  std::vector<std::shared_ptr<srf_engine::device::CommandInterface>> export_command_interfaces() override { return command_; }
  bool read(double, double) override { /* read from the device into state_[i]->set(...) */ return true; }
  bool write(double, double) override { /* send command_[i]->get() to the device */ return true; }
 private:
  std::vector<std::shared_ptr<srf_engine::device::StateInterface>> state_;
  std::vector<std::shared_ptr<srf_engine::device::CommandInterface>> command_;
};
```

### Writing your own Controller

Derive from `Controller` and implement `update()` · `type()` (and, if needed, `on_init` · `on_configure` · `on_activate` · `on_deactivate` · `on_cleanup`, `command_interface_names()`), then `add` it to the registry returned by `builtin_controllers()` and pass that as the constructor's last argument. In `on_init(ControllerContext&)`, use `context.node->declare_parameter(context.name + ".x", …)`, `context.state("j/position")` and `context.command("j/position")`.

## Similarities and differences with ROS 2 ros2_control

| | ros2_control | SRF |
|---|---|---|
| Hardware | `hardware_interface::SystemInterface` + URDF `<ros2_control>` tag | `Control` + `ControlRegistry` (owned) or pass `Control&` directly. No URDF tag |
| Interface values | Handles (loaned interfaces) | Shared `shared_ptr` + atomic |
| Controller type names | `joint_trajectory_controller/JointTrajectoryController` … | **Same** |
| Services | list / load / configure / switch / unload / list_hardware … | **5: list_controllers · list_controller_types · load · configure · switch** |
| Claims | Interfaces are loaned to the active controller (others cannot access them) | Only name conflicts are checked at activation. Every controller can see every interface |
| Lifecycle | rclcpp_lifecycle (cleanup can return to unconfigured) | 4 states, cleanup only on destruction, no unload |
| Per-hardware rate | A single update_rate (recent versions have per-hardware rates) | Per-Control read/write periods via DeviceManager |

## Caveats and limitations

- Claims are **a promise**. Controllers receive every interface through `ControllerContext`, so writing to an interface not listed in `command_interface_names()` cannot be prevented.
- To start a new controller through the `load_controller` service, its parameters such as `<name>.type` **must already be in the constructor's parameter map** (otherwise they are declared empty and loading fails).
- In external mode the ControllerManagerNode calls `export_*_interfaces()` in its constructor, so a `Control` must be able to export interfaces even before `start()` (DeviceManager's `start()` is called afterwards).
- In owned mode, update runs on a node timer (executor thread), so real-time behavior is not guaranteed. Use external mode on real hardware.

## Related docs

- [Node list](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README.md) (srf-engine)
- [moveit](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/README.md) — sends trajectories to JTC
- [nav2](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README.md) — produces `cmd_vel`
- [diff_drive_odometry](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/diff_drive_odometry.md) (srf-localization) — standalone node that computes odometry from `joint_states` alone

## Source

- [`include/srf_control/`](../include/srf_control/) — `controller.hpp` · `nodes/controller_manager_node.hpp` · `controllers/`
- [`src/`](../src/) — implementation; `builtin_controllers()` is in `nodes/controller_manager_node.cpp`
- [`tests/`](../tests/) — `test_control.cpp` (controller manager and controllers)
