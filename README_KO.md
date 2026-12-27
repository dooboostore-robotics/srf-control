[English](README.md) · 한국어

# srf-control — 하드웨어 제어 (ros2_control 자리)

**로봇을 켜 둔 채, 제어기를 바꿔 끼운다.** 아래에는 모터, 위에는 제어기가 있다. 이름은 ros2_control과 같다. [소개 페이지](https://dooboostore-robotics.github.io/package/srf-control).

```mermaid
flowchart LR
    DEV["장치<br/>모터 보드<br/>시뮬레이터"] -- "read()" --> SI["state 인터페이스<br/>joint1/position …"]
    SI --> C["켜져 있는 controller<br/>ControllerManagerNode"]
    IN["cmd_vel<br/>follow_joint_trajectory<br/>arm_joint_command"] --> C
    C --> OUT["joint_states<br/>odom"]
    C --> CI["command 인터페이스<br/>joint1/position …"]
    CI -- "write()" --> DEV
```

| 하드웨어는 인터페이스 하나로 | 제어기도 들어 있다 | 관절은 누가 쥐고 있나 |
|---|---|---|
| `read()`와 `write()`를 한 번만 쓴다. 시뮬레이터도 진짜 보드도 같은 자리에 꽂힌다. | 바퀴, 관절 trajectory, 관절 명령 그대로 전하기, 관절 상태. | 켜진 제어기 둘이 같은 관절을 쥘 수 없다. 바꾸면 넘겨준다. |

## 해 보기: 프로그램에서 손으로

관절 하나에 제어기 둘. 프로그램이 도는 중에 바꾼다:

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

바꿀 때 내려가는 제어기가 하던 동작은 취소된다. 여기서는 모터를 지어냈다. [빌드](#빌드)대로 빌드한다.

## 무엇이 들어 있나

> **요약**: `Control`이 하드웨어를 이름 붙은 값(state / command 인터페이스)으로 내놓고, controller가 매 주기 그 값을 읽고 쓴다. `ControllerManagerNode`는 controller를 올리고 바꿔 끼우며, `ControlManager`는 읽기 → 갱신 → 쓰기 루프를 돌린다. 내장 controller: joint state broadcaster, joint trajectory, forward command, diff drive. ROS 2의 `ros2_control` · `ros2_controllers` 자리다.

[srf 패밀리](https://github.com/dooboostore-robotics/srf/blob/main/README_KO.md#srf-패밀리)의 하나로, [srf-engine](https://github.com/dooboostore-robotics/srf-engine) 위에 만든 static 라이브러리 하나, `srf_control`(CMake target `srf_control::srf_control`)이다. srf-engine에서 떼어 냈다(예전에는 `srf_engine/control/`, namespace `srf_engine::control`). 노드 이름, 토픽, 서비스, 파라미터는 그대로다.

| 헤더 | 내용 |
|---|---|
| `srf_control/control.hpp` | `Control`(하드웨어 인터페이스), `StateInterface`, `CommandInterface`, `ControlRegistry`(이름 → 만드는 함수, srf-engine 의 [`PluginRegistry`](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/plugins_KO.md)) |
| `srf_control/control_manager.hpp` | `ControlManager` — 읽기 · 쓰기 루프 — [문서](docs/control_KO.md#controlmanager) |
| `srf_control/controller.hpp` | `Controller`, `ControllerRegistry`, `builtin_controllers()` |
| `srf_control/nodes/controller_manager_node.hpp` | `ControllerManagerNode` — [문서](docs/control_KO.md#controllermanagernode) |
| `srf_control/controllers/` | `JointStateBroadcaster`([문서](docs/joint_state_broadcaster_KO.md)), `JointTrajectoryController`, `ForwardCommandController`, `DiffDriveController`([파라미터](docs/control_KO.md#controller-파라미터)) |

## 흐름

짜임 · 스레드 · 한 주기가 가는 차례: [architecture](docs/architecture_KO.md).

controller manager의 서비스 메시지는 srf-engine에 있다(`srf_engine/msgs/controller_manager_msgs.hpp`). 서비스를 부르기만 하는 프로그램은 이 라이브러리가 없어도 된다.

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
#include "opencr_srf/nodes/opencr_node.hpp"
#include "opencr_srf/opencr_control.hpp"
#include "srf_control/control_manager.hpp"
#include "srf_control/nodes/controller_manager_node.hpp"

srf_control::ControlManager controls(context);                    // context 뒤, 노드보다 먼저
opencr_srf::OpenCrNode opencr(context, controls, board);          // 드라이버 노드가 자기 Control을 붙인다 (예: opencr-srf)
srf_control::ControllerManagerNode manager(context, "controller_manager", parameters, opencr.control());
controls.set_control_hook([&](double time, double period) { manager.update(time, period); }, 0.01);
(void)controls.start();
// …
controls.stop();                                                  // 가장 먼저: 노드와 장치가 사라지기 전에
```

실행 방식, 수명 주기, 서비스, 파라미터 전부: [docs/control.md](docs/control_KO.md).

## 라이선스

MIT — [LICENSE](LICENSE) 참고.
