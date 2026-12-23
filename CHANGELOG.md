# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- Hardware control, moved out of [srf-engine](https://github.com/dooboostore-robotics/srf-engine) with its tests and docs: `Control`, `ControlManager`, `Controller`, `ControllerManagerNode`, `JointStateBroadcaster`, `JointTrajectoryController`, `ForwardCommandController`, `DiffDriveController` (were `srf_engine::control::`, headers `srf_engine/control/`; now `srf_control::`, headers `srf_control/`, `srf_control/nodes/` and `srf_control/controllers/`). Node names, topics, services, parameters and behaviour are unchanged. The service messages stay in srf-engine (`srf_engine::msgs::controller_manager_msgs`).
- `ControlManager(context)`: the app owns the manager and hands it to its hardware nodes (it was `Context::controls()`; `set_time_source` is gone, the context's time source is always used).
