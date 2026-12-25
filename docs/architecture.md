English · [한국어](architecture_KO.md)

# Architecture

> **Summary**: Hardware and controllers never call each other. A `Control` keeps named atomic values, the controllers read and write those values, and one loop runs read → controllers → write. How to use it, the services and every parameter are in [control](control.md).

## Parts

```mermaid
flowchart TB
    CM["ControlManager<br/>the loop"] -- "read() · write()" --> CTL["Control<br/>one per device"]
    CM -- "hook: update(time, period)" --> CMN["ControllerManagerNode"]
    CTL --- V["state · command interfaces<br/>shared atomic values"]
    CMN -- "update()" --> K["active controllers"]
    K --- V
    SRV["services<br/>list · load<br/>configure · switch"] --> CMN
```

This is the external mode, for a real robot. In the owned mode there is no `ControlManager`: a timer of `ControllerManagerNode` does the read, the update and the write ([two modes](control.md#two-execution-modes)).

| Part | Code | What it does |
|---|---|---|
| interfaces | `StateInterface`, `CommandInterface` (`control.hpp`) | One named `std::atomic<double>` each, shared by the hardware and the controllers |
| hardware | `Control`, `ControlRegistry` (`control.hpp`) | Copies device → state and command → device; written by the project or a driver repository |
| loop | `ControlManager` (`control_manager.hpp`) | Calls each `Control` at its own read and write period, and the hook between them |
| manager | `ControllerManagerNode` (`nodes/controller_manager_node.hpp`) | Loads, configures and switches controllers; refuses two active ones on the same command |
| controllers | `Controller` and the four in `controllers/` | Turn topics and actions into commands, and states into topics |

## Threads

| Work | Thread |
|---|---|
| The loop, real time | One thread of `ControlManager`, on the steady clock |
| The loop, simulated time | No thread of its own: the one that advances the time |
| The loop, owned mode | The executor of srf-engine (a timer of the node) |
| `cmd_vel`, `arm_joint_command` | The executor of srf-engine |
| Services of the manager | The thread of the caller |
| A trajectory goal | The worker thread of the action server; it only hands over the trajectory and waits |

One mutex in `ControllerManagerNode` guards the controllers: a switch never happens in the middle of an update, and the loop waits while a controller is loaded or switched. `ControlManager` holds its own mutex during a cycle, so `add` and `remove` wait for the end of the cycle; do not call them from the hook.

## Flow

One cycle of the loop. Each step runs only when its own period is due:

```mermaid
sequenceDiagram
    participant L as ControlManager
    participant H as Control
    participant M as ControllerManagerNode
    participant C as active controllers
    L->>H: read(time, period)
    Note over H: device → state interfaces
    L->>M: hook: update(time, period)
    M->>C: update(now, period)
    Note over C: state → command interfaces
    L->>H: write(time, period)
    Note over H: command interfaces → device
    opt a step fails
        Note over L: count it and go on<br/>(read failed: arm trajectory ends)
    end
```

A trajectory goal of `JointTrajectoryController`:

```mermaid
sequenceDiagram
    participant A as action client
    participant W as action server
    participant U as update()
    A->>W: goal
    alt controller not active
        W-->>A: refused
    else trajectory not valid
        W-->>A: INVALID_TRAJECTORY
    else
        W->>U: trajectory
        loop every cycle
            Note over U: interpolate, write the command
            W-->>A: feedback, at most 10 per second
        end
        alt duration + goal_time_tolerance passed
            Note over U: keep the last point
            W-->>A: SUCCESSFUL
        else cancel
            Note over U: hold the present position
            W-->>A: canceled
        else controller deactivated, or hardware lost
            W-->>A: canceled, INVALID_GOAL
        end
    end
```

## States

A controller is `unconfigured`, `inactive`, `active` or `finalized` (`ControllerManagerNode::State`). Only an active one is updated. The diagram and the rules of a switch are in [Controller lifecycle](control.md#controller-lifecycle).

## Messages

This repository defines no message type. It uses those of [srf-engine](https://github.com/dooboostore-robotics/srf-engine): `JointState`, `Twist`, `Odometry` and `TFMessage`, `FollowJointTrajectory` and `JointTrajectoryControllerState` of `msgs::control`, and `msgs::controller_manager_msgs` for the services.
