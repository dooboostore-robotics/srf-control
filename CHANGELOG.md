# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- Hardware control, moved out of [srf-engine](https://github.com/dooboostore-robotics/srf-engine) with its tests and docs: `Control`, `ControlManager`, `Controller`, `ControllerManagerNode`, `JointStateBroadcaster`, `JointTrajectoryController`, `ForwardCommandController`, `DiffDriveController` (were `srf_engine::control::`, headers `srf_engine/control/`; now `srf_control::`, headers `srf_control/`, `srf_control/nodes/` and `srf_control/controllers/`). Node names, topics, services, parameters and behaviour are unchanged. The service messages stay in srf-engine (`srf_engine::msgs::controller_manager_msgs`).
- `ControlManager(context)`: the app owns the manager and hands it to its hardware nodes (it was `Context::controls()`; `set_time_source` is gone, the context's time source is always used).

### Changed

- `ControlRegistry` and `ControllerRegistry` are `srf_engine::PluginRegistry` (needs the srf-engine with `plugin.hpp`). Removed: `ControlFactory`, `ControllerFactory`.

### Fixed

- `JointTrajectoryController`: with a `Control` run by `ControlManager`, it took the joint positions before the first `read()`, 0, as the pose to hold, and pulled the arm to zero at start. It now commands nothing and refuses goals until the hardware has been read.
- `JointTrajectoryController`: when the hardware cannot be read (`Control::read()` returns `false`, e.g. the cable is out) the running and the waiting goals end as canceled with `INVALID_GOAL`, and new ones are refused until it is back. The trajectory used to run on without the arm, and the arm jumped to it when the cable was back. New: `Control::read_ok()`, `ControllerContext::hardware`.
- `JointTrajectoryController`: a goal that is running or waiting when the controller is deactivated ends as canceled with `INVALID_GOAL` (ros2_controllers: the same code, status aborted). The running one used to end as `SUCCESSFUL`, and the waiting one did not end until the controller was activated again.
