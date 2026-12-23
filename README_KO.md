[English](README.md) · 한국어

# srf-control — 하드웨어 제어 (ros2_control 자리)

> **요약**: `Control`이 하드웨어를 이름 붙은 값(state / command interface)으로 내놓고, controller가 매 주기 그 값을 읽고 쓴다. `ControllerManagerNode`는 controller를 올리고 바꿔 끼우며, `ControlManager`는 읽기 → 갱신 → 쓰기 루프를 돌린다. 내장 controller: joint state broadcaster, joint trajectory, forward command, diff drive. ROS 2의 `ros2_control` · `ros2_controllers` 자리다.

[srf 패밀리](https://github.com/dooboostore-robotics/srf#the-srf-family)의 하나로, [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 위에 만든 static 라이브러리 하나, `srf_control`(CMake target `srf_control::srf_control`)이다. srf-engine에서 떼어 냈다(예전에는 `srf_engine/control/`, namespace `srf_engine::control`). node 이름, topic, service, 파라미터는 그대로다.

| 헤더 | 내용 |
|---|---|
| `srf_control/control.hpp` | `Control`(hardware interface), `StateInterface`, `CommandInterface`, `ControlRegistry` |
| `srf_control/control_manager.hpp` | `ControlManager` — 읽기 · 쓰기 루프 — [문서](docs/control.md#controlmanager) |
| `srf_control/controller.hpp` | `Controller`, `ControllerRegistry`, `builtin_controllers()` |
| `srf_control/nodes/controller_manager_node.hpp` | `ControllerManagerNode` — [문서](docs/control.md#controllermanagernode) |
| `srf_control/controllers/` | `JointStateBroadcaster`([문서](docs/joint_state_broadcaster.md)), `JointTrajectoryController`, `ForwardCommandController`, `DiffDriveController`([파라미터](docs/control.md#controller-parameters)) |

controller manager의 service 메시지는 srf-engine에 있다(`srf_engine/msgs/controller_manager_msgs.hpp`). service를 부르기만 하는 프로그램은 이 라이브러리가 없어도 된다.

## 빌드

srf-engine을 이 repo 옆에 둔다(또는 `-DSRF_ENGINE_DIR=`를 준다. 둘 다 없으면 GitHub에서 한 번 받아 온다):

```bash
git clone https://github.com/dooboostore-robotics/srf-engine.git
git clone https://github.com/dooboostore-robotics/srf-control.git && cd srf-control
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure      # srf_control_tests
```

내 프로젝트에서는 srf-engine 다음에:

```cmake
add_subdirectory(../srf-control srf_control)
target_link_libraries(my_robot PRIVATE srf_control::srf_control)
```

## 사용법

```cpp
#include "srf_control/control_manager.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"

srf_control::ControlManager controls(context);                    // context 뒤, node보다 먼저
opencr_srf::OpenCrNode opencr(context, controls, board);          // 드라이버 node가 자기 Control을 붙인다 (예: opencr-srf)
srf_control::ControllerManagerNode manager(context, "controller_manager", parameters, opencr.control());
controls.set_control_hook([&](double time, double period) { manager.update(time, period); }, 0.01);
(void)controls.start();
// …
controls.stop();                                                  // 가장 먼저: node와 장치가 사라지기 전에
```

실행 방식, 수명 주기, service, 파라미터 전부: [docs/control.md](docs/control.md).

## 라이선스

MIT — [LICENSE](LICENSE) 참고.
