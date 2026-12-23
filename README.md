English · [한국어](README_KO.md)

# srf-control — hardware control (ros2_control equivalent)

> **Summary**: `Control` exposes a piece of hardware as named values (state / command interfaces), controllers read and write those values every cycle, `ControllerManagerNode` loads and switches the controllers and `ControlManager` runs the read → update → write loop. Built in: joint state broadcaster, joint trajectory, forward command and diff drive controllers. The place of ROS 2's `ros2_control` and `ros2_controllers`.

Part of the [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family): one static library, `srf_control` (CMake target `srf_control::srf_control`), built on [srf-engine](https://github.com/dooboostore-robotics/srf-engine). Moved out of srf-engine (was `srf_engine/control/`, namespace `srf_engine::control`). Node names, topics, services and parameters are unchanged.

| Header | Contents |
|---|---|
| `srf_control/control.hpp` | `Control` (hardware interface), `StateInterface`, `CommandInterface`, `ControlRegistry` |
| `srf_control/control_manager.hpp` | `ControlManager` — the read / write loop — [docs](docs/control.md#controlmanager) |
| `srf_control/controller.hpp` | `Controller`, `ControllerRegistry`, `builtin_controllers()` |
| `srf_control/nodes/controller_manager_node.hpp` | `ControllerManagerNode` — [docs](docs/control.md#controllermanagernode) |
| `srf_control/controllers/` | `JointStateBroadcaster` ([docs](docs/joint_state_broadcaster.md)), `JointTrajectoryController`, `ForwardCommandController`, `DiffDriveController` ([parameters](docs/control.md#controller-parameters)) |

The controller manager's service messages are in srf-engine (`srf_engine/msgs/controller_manager_msgs.hpp`): a program that only calls the services does not need this library.

## Build

Put srf-engine next to this repo (or pass `-DSRF_ENGINE_DIR=`; without either it is fetched from GitHub once):

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-control.git && cd srf-control
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_control_tests
```

In your project, after srf-engine:

```cmake
add_subdirectory(../srf-control srf_control)
target_link_libraries(my_robot PRIVATE srf_control::srf_control)
```

## Usage

```cpp
#include "srf_control/control_manager.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"

srf_control::ControlManager controls(context);                    // after the context, before the nodes
opencr_srf::OpenCrNode opencr(context, controls, board);          // a driver node adds its Control (here: opencr-srf)
srf_control::ControllerManagerNode manager(context, "controller_manager", parameters, opencr.control());
controls.set_control_hook([&](double time, double period) { manager.update(time, period); }, 0.01);
(void)controls.start();
// …
controls.stop();                                                  // first, before the nodes and devices go
```

Execution modes, lifecycle, services and every parameter: [docs/control.md](docs/control.md).

## License

MIT — see [LICENSE](LICENSE).
