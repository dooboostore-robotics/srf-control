# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- Hardware control, moved out of [srf-engine](https://github.com/dooboostore-robotics/srf-engine) with its tests and docs: `Control`, `ControlManager`, `Controller`, `ControllerManagerNode`, `JointStateBroadcaster`, `JointTrajectoryController`, `ForwardCommandController`, `DiffDriveController` (were `srf_engine::control::`, headers `srf_engine/control/`; now `srf_control::`, headers `srf_control/`, `srf_control/nodes/` and `srf_control/controllers/`). Node names, topics, services, parameters and behaviour are unchanged. The service messages stay in srf-engine (`srf_engine::msgs::controller_manager_msgs`).
- `ControlManager(context)`: the app owns the manager and hands it to its hardware nodes (it was `Context::controls()`; `set_time_source` is gone, the context's time source is always used).
- `JointTrajectoryController` can be derived from: `refusal()` refuses a goal with a reason, `held()` says where to stand, `newest_only()` lets a new goal replace the running one, `needs_sender()` cancels a goal when the App that sent it is gone, `stopped()` ends a goal that the arm cannot follow any more (E-STOP, no torque). Without them it behaves as before.
- `JointTrajectoryController` reads `header.stamp`, as ros2_controllers: 0 begins now, a later time waits for it on the path before, points in the past are skipped. It was ignored: a goal with a time in the past now begins further on, and one that is wholly over is refused. So is one that would make the arm hurry to its next point, and one further ahead than the new parameter `max_stamp_ahead` (3 s).

### Changed

- **Breaking**: `Control`, `StateInterface`, `CommandInterface`, `ControlRegistry` and the read / write loop are in srf-engine now (`srf_engine::device`). `ControlManager` is gone: use `context.devices()`. A `Control` has `start()` and `stop()` (were `on_init`, `on_activate`, `on_deactivate`). srf-control keeps the controllers and `ControllerManagerNode`.
- `ControlRegistry` and `ControllerRegistry` are `srf_engine::PluginRegistry` (needs the srf-engine with `plugin.hpp`). Removed: `ControlFactory`, `ControllerFactory`.

### Fixed

- `JointTrajectoryController` with `newest_only()`: the arm no longer stands while `refusal()` looks at the next goal. With goals at 50 Hz and a collision check of some ms it stood about half of the time. The path before goes on until the new one takes over, and also when the new one is refused, as in ros2_controllers. **Breaking**: `refusal(goal, start)` gets the place where the new path begins. Of goals that come close together the last one received wins, and a `stopped()` during the look ends the new goal also when it is over before the look ends.

- `JointTrajectoryController`: a trajectory whose first point is later than 0 s made the arm jump to that point at once. It now goes there in that time, as in ros2_controllers.
- `JointTrajectoryController`: with a `Control` run by `ControlManager`, it took the joint positions before the first `read()`, 0, as the pose to hold, and pulled the arm to zero at start. It now commands nothing and refuses goals until the hardware has been read.
- `JointTrajectoryController`: when the hardware cannot be read (`Control::read()` returns `false`, e.g. the cable is out) the running and the waiting goals end as canceled with `INVALID_GOAL`, and new ones are refused until it is back. The trajectory used to run on without the arm, and the arm jumped to it when the cable was back. New: `Control::read_ok()`, `ControllerContext::hardware`.
- `JointTrajectoryController`: a goal that is running or waiting when the controller is deactivated ends as canceled with `INVALID_GOAL` (ros2_controllers: the same code, status aborted). The running one used to end as `SUCCESSFUL`, and the waiting one did not end until the controller was activated again.
