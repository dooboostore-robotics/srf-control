English · [한국어](README_KO.md)

# srf-control — hardware control (ros2_control equivalent)

**Swap the controller. Keep the robot running.** Motors in, controllers on top, named as in ros2_control. [See it on the site](https://dooboostore-robotics.github.io/package/srf-control).

```mermaid
flowchart LR
    DEV["device<br/>motor board · simulator"] -- "read()" --> SI["state interfaces<br/>joint1/position …"]
    SI --> C["active controllers<br/>in ControllerManagerNode"]
    IN["cmd_vel<br/>follow_joint_trajectory<br/>arm_joint_command"] --> C
    C --> OUT["joint_states<br/>odom"]
    C --> CI["command interfaces<br/>joint1/position …"]
    CI -- "write()" --> DEV
```

| One interface for the hardware | Controllers included | Who holds the joint? |
|---|---|---|
| Write `read()` and `write()` once. The simulator and the real board fit the same place. | Wheels, joint trajectories, plain joint commands and joint states. | Two active controllers cannot claim the same joint. A switch hands it over. |

## Try it: from program to hand

One joint, two controllers. The switch happens while the program runs:

```text
program: active
by_hand: inactive
-- switched --
program: inactive
by_hand: active
```

```cpp
#include <cstdio>
#include "srf_control/nodes/controller_manager_node.hpp"
using namespace srf_control;

struct Motor final : Control {  // stands in for a motor board with one joint
  using State = std::shared_ptr<StateInterface>;
  using Command = std::shared_ptr<CommandInterface>;
  State state = std::make_shared<StateInterface>("joint1/position");
  Command command = std::make_shared<CommandInterface>("joint1/position");
  std::vector<State> export_state_interfaces() override { return {state}; }
  std::vector<Command> export_command_interfaces() override { return {command}; }
  bool read(double, double) override { return true; }
  bool write(double, double) override { return state->set(command->get()), true; }
};

int main() {
  using Names = std::vector<std::string>;
  srf_engine::Context context;
  Motor motor;
  const std::string type = "forward_command_controller/ForwardCommandController";
  ControllerManagerNode manager(context, "controller_manager", {
      {"controller_plugins", Names{"program", "by_hand"}},
      {"program.type", type}, {"program.joints", Names{"joint1"}},
      {"by_hand.type", type}, {"by_hand.joints", Names{"joint1"}},
      {"by_hand.command_topic", std::string("arm/hand")},
      {"by_hand.auto_activate", false}}, motor);
  const auto show = [&] {
    for (const auto& name : manager.controller_names())
      std::printf("%s: %s\n", name.c_str(),
                  manager.state_text(manager.state_of(name)).c_str());
  };
  show();
  if (!manager.switch_controller({"by_hand"}, {"program"})) return 1;
  std::puts("-- switched --");
  show();
}
```

A motion the old controller was still running is canceled by the switch. The motor is made up here. Build it as in [Build](#build).

## What is inside

> **Summary**: `Control` exposes a piece of hardware as named values (state / command interfaces), controllers read and write those values every cycle, `ControllerManagerNode` loads and switches the controllers and `ControlManager` runs the read → update → write loop. Built in: joint state broadcaster, joint trajectory, forward command and diff drive controllers. The place of ROS 2's `ros2_control` and `ros2_controllers`.

Part of the [srf family](https://github.com/dooboostore-robotics/srf#the-srf-family): one static library, `srf_control` (CMake target `srf_control::srf_control`), built on [srf-engine](https://github.com/dooboostore-robotics/srf-engine). Moved out of srf-engine (was `srf_engine/control/`, namespace `srf_engine::control`). Node names, topics, services and parameters are unchanged.

| Header | Contents |
|---|---|
| `srf_control/control.hpp` | `Control` (hardware interface), `StateInterface`, `CommandInterface`, `ControlRegistry` (name → factory, srf-engine's [`PluginRegistry`](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/plugins.md)) |
| `srf_control/control_manager.hpp` | `ControlManager` — the read / write loop — [docs](docs/control.md#controlmanager) |
| `srf_control/controller.hpp` | `Controller`, `ControllerRegistry`, `builtin_controllers()` |
| `srf_control/nodes/controller_manager_node.hpp` | `ControllerManagerNode` — [docs](docs/control.md#controllermanagernode) |
| `srf_control/controllers/` | `JointStateBroadcaster` ([docs](docs/joint_state_broadcaster.md)), `JointTrajectoryController`, `ForwardCommandController`, `DiffDriveController` ([parameters](docs/control.md#controller-parameters)) |

## Flow

Parts, threads and the course of one cycle: [architecture](docs/architecture.md).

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
#include "opencr_srf/nodes/opencr_node.hpp"
#include "opencr_srf/opencr_control.hpp"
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
