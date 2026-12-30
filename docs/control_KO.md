[English](control.md) · 한국어

# control — 하드웨어 제어 계층 (ros2_control 자리)

> **한 줄로**: 작게 만든 ros2_control이다. 하드웨어 한 덩어리를 **이름 붙은 값**(state / command 인터페이스)으로 내놓는 `Control`, 매 주기 그 값을 읽고 쓰는 **controller**(`Controller`), 둘을 이어 주고 수명 주기 · 충돌 · 시간을 관리하는 **관리자**(`ControllerManagerNode` / `DeviceManager`)로 되어 있다.

## 언제 쓰나

- 모터 보드, 팔, 바퀴 같은 **진짜 장치를 SRF에 붙일 때** — `Control` 하나만 만들면 joint state broadcaster, 궤적 실행, 차동 구동, 수동 명령 controller를 그대로 쓴다.
- 같은 관절을 **궤적 실행(JTC)과 수동 조작(forward) 사이에서 바꿔 가며** 써야 할 때 (`switch_controller`).

부품, 스레드, 한 주기와 궤적 하나가 가는 길: [구조](architecture_KO.md).

## 구성 요소 한눈에

| 이름 | 하는 일 | 문서 |
|---|---|---|
| `Control` | 하드웨어 어댑터 — 인터페이스를 내놓고 `read()` · `write()`를 한다 | 이 문서 |
| `DeviceManager` | `Control` 여러 개를 **저마다의 읽기 / 쓰기 주기로** 돌리는 실시간 루프 (+ control hook) | 이 문서 |
| `ControllerManagerNode` | 노드. controller를 올리고, 설정하고, 켜고, 바꾼다. `update()` 루프, 서비스 5개 | 이 문서 |
| `JointStateBroadcaster` | position(+velocity, effort) state → `joint_states` | [joint_state_broadcaster.md](joint_state_broadcaster_KO.md) |
| `JointTrajectoryController` | `FollowJointTrajectory` 액션 → 보간한 position command | [`joint_trajectory_controller.hpp`](../include/srf_control/controllers/joint_trajectory_controller.hpp) |
| `ForwardCommandController` | `JointState` 토픽 → position command 그대로 | [`forward_command_controller.hpp`](../include/srf_control/controllers/forward_command_controller.hpp) |
| `DiffDriveController` | `cmd_vel` → 바퀴 velocity command, 바퀴 position → `odom` | [`diff_drive_controller.hpp`](../include/srf_control/controllers/diff_drive_controller.hpp) |

## 전체 그림

```mermaid
flowchart LR
  subgraph HW["Control (하드웨어 어댑터, 프로젝트가 만든다)"]
    SI["state 인터페이스<br/>joint1/position<br/>wheel_left_joint/position …"]
    CI["command 인터페이스<br/>joint1/position<br/>wheel_left_joint/velocity …"]
  end
  subgraph CM["ControllerManagerNode (노드)"]
    JSB["joint_state_broadcaster"]
    JTC["joint_trajectory_controller"]
    FWD["arm_command_controller<br/>(forward, 보통은 꺼져 있다)"]
    DD["diff_drive_controller"]
  end
  SI --> JSB -- "joint_states" --> OUT1["move_group · robot_state_publisher"]
  SI --> JTC
  SI --> DD -- "odom" --> OUT2["ekf"]
  MV["move_group"] -- "follow_joint_trajectory" --> JTC
  TEL["뷰어의 슬라이더"] -- "arm_joint_command" --> FWD
  NAV["nav2 → … → cmd_vel"] --> DD
  JTC --> CI
  FWD --> CI
  DD --> CI
```

`StateInterface`와 `CommandInterface`는 `shared_ptr`로 **하드웨어와 controller가 같은 객체를 함께 쓴다**. 값은 `std::atomic<double>`이라 하드웨어 루프와 controller가 서로 다른 스레드에서 읽고 써도 안전하다. 이름은 `<joint>/<kind>` 꼴이다(`position`, `velocity`, `effort`).

## Control — 하드웨어 어댑터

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

`Control`은 srf-engine의 `srf_engine::device`에 있다. 읽기만 하는 장치는 `Sensor`이고, 둘의 부모가 `Device`다. srf-control은 기본 `Control`을 주지 않는다. 프로젝트나 드라이버 저장소가 만든다(OpenCR 보드, 시뮬레이터 …). 실제 연결을 켜고 끄는 일은 `srf_engine::hardware::Hardware`가 따로 맡는다.

## 두 가지 실행 방식

```mermaid
flowchart TB
  subgraph A["① ControllerManagerNode가 하드웨어를 소유한다"]
    direction LR
    A1["hardware.plugin으로<br/>ControlRegistry에서 만든다"] --> A2["start()<br/>한 번 읽기"]
    A2 --> A3["타이머 1/update_rate:<br/>읽기 → 켜져 있는 controller 갱신 → 쓰기"]
  end
  subgraph B["② DeviceManager가 하드웨어를 돌린다 (진짜 로봇 앱)"]
    direction LR
    B1["context.devices().add(control, name,<br/>read_period, write_period)"] --> B2["set_control_hook(<br/>cm.update(time, period), period)"]
    B2 --> B3["전용 스레드 (steady clock):<br/>때가 된 읽기 → hook → 때가 된 쓰기"]
    B4["ControllerManagerNode(…, Control&)<br/>타이머 없음, update(time, period)만"] -.-> B2
  end
```

| | ① 직접 소유 방식 | ② 외부 방식 |
|---|---|---|
| 생성자 | `ControllerManagerNode(ctx, name, params, ControlRegistry, controllers)` | `ControllerManagerNode(ctx, name, params, Control&, controllers)` |
| 하드웨어 수명 주기 | ControllerManagerNode가 `start()` · (사라질 때) `stop()`를 부른다 | DeviceManager가 `start()` · `stop()`에서 부른다 |
| 읽기 / 쓰기 주기 | `update_rate` 하나로 같이 | Control마다 따로 (`write_period=0`이면 쓰지 않는다) |
| controller 갱신 | 같은 타이머 | DeviceManager의 hook이 `update(time, period)`를 부른다 |
| `hardware.plugin` | **필수** (비어 있으면 예외) | 쓰지 않음 |

### DeviceManager

`Context`마다 하나 있다: `context.devices()`. 드라이버 노드는 만들어질 때 자기 `Sensor`와 `Control`을 넣고 사라질 때 뺀다. 그래서 앱은 노드를 만들고 `start()`를 한 번 부르기만 하면 된다(예: [opencr-srf](https://github.com/dooboostore-robotics/opencr-srf)).

**차례**: 노드를 다 만든 뒤 `start()`, 끌 때는 노드와 장치를 없애기 전에 `stop()`을 먼저 부른다.

센서와 제어는 루프가 따로다. 느린 센서가 제어를 늦추지 않는다. 시뮬레이션 시간에서는 스레드가 없다. 시간을 옮기는 스레드에서 한 단계마다 센서, 제어 차례로 돈다. 그래서 어떤 배속에서도 같은 시각에 돈다.

| 함수 | 설명 |
|---|---|
| `add(control, name, read_period, write_period)` · `add(sensor, name, period)` | 언제든 부를 수 있다. 이미 돌고 있으면 그 자리에서 `start()`를 부른다. 이름이 비었거나 겹치거나, 읽기 주기 ≤ 0, `write_period < 0`이거나, `Control`의 `start()`가 실패하면 `false` |
| `remove(name)` | 언제든 부를 수 있다. 돌고 있으면 먼저 `stop()`을 부른다. 주인은 장치를 없애기 전에 이 함수로 뺀다 |
| `set_control_hook(hook, period)` | 읽기와 쓰기 사이에 `period`마다 `hook(time, period)`를 부른다. `start()` 전에 부른다. 시작한 뒤거나 `period ≤ 0`이면 아무 일도 하지 않는다 |
| `start(run_loop = true)` | 모든 장치를 켜고 루프를 시작한다. 이미 돌고 있거나 `Control` 하나라도 못 켜면 `false` (이미 켠 것들은 다시 끈다). 못 켠 센서는 로그로 알리고 나머지는 돈다 |
| `poll(time)` | 한 번만 돌린다(`run_loop=false`인 시험용). 실패한 수를 돌려준다 |
| `stop()` | 제어 루프, 센서 루프 차례로 멈추고 장치를 거꾸로 된 차례로 끈다 |
| `sensor_counts()` · `control_counts()` | `missed`(제때 못 돈 횟수), `read_failures`, `write_failures`, `hook_failures`. 마지막 `read()`의 결과는 `Device::read_ok()`이고, controller는 `context().hardware`로 물어볼 수 있다 |

제때를 놓치면 밀린 것을 몰아서 돌지 않는다. 다음은 "지금 + 주기"다.

## ControllerManagerNode

### controller 수명 주기

```mermaid
stateDiagram-v2
  [*] --> Unconfigured: load_controller<br/>(registry.create + on_init)
  Unconfigured --> Inactive: configure_controller<br/>(on_configure)
  Inactive --> Active: switch_controller start<br/>(충돌 검사 → on_activate)
  Active --> Inactive: switch_controller stop<br/>(on_deactivate)
  Inactive --> Finalized: 노드가 사라짐 (on_cleanup)
  Active --> Finalized: 노드가 사라짐 (on_deactivate → on_cleanup)
  Unconfigured --> Finalized: 노드가 사라짐 (on_cleanup)
```

생성자는 `controller_plugins`의 이름마다 **load → configure**를 하고, `<name>.auto_activate`(기본 `true`)인 controller를 `switch_controller(start, {}, strict)` 한 번으로 모두 켠다. load나 configure가 실패하면 생성자가 예외를 던지고, 켜기가 실패하면 경고 로그만 남긴다.

### command 인터페이스 차지하기

```mermaid
flowchart LR
  S["시작 요청: arm_command_controller"] --> Q{"command_interface_names() 가운데<br/>다른 Active controller가 쓰는 것이 있나?"}
  Q -- 예 --> N["켜기 실패 (오류 로그)"]
  Q -- 아니오 --> Y["on_activate → Active"]
```

JTC와 forward controller는 둘 다 `joint1/position`을 쓰므로 함께 켜 둘 수 없다. 바꿀 때는 **끄기와 켜기를 한 요청에 같이** 보낸다(끄기를 먼저 처리한다). JSB처럼 command를 쓰지 않는 controller는 언제든 켤 수 있다.

### 갱신 루프

Active인 controller만 `update(time, period)`를 받는다. `time`은 노드 시계의 `now()`다(외부 방식에서도 hook이 넘긴 `time`은 쓰지 않고 `now()`를 다시 읽는다. 그래야 `cmd_vel`을 받은 시각과 같은 시계가 된다).

### 서비스

메시지는 srf-engine에 있다(`srf_engine::msgs::controller_manager_msgs`, `srf_engine/msgs/controller_manager_msgs.hpp`). 그래서 부르기만 하는 프로그램(뷰어)은 srf-control이 없어도 된다.

| 이름 | 요청 | 응답 |
|---|---|---|
| `<node>/list_controllers` | (없음) | `name[]`, `type[]`, `state[]` (`unconfigured` · `inactive` · `active` · `finalized`) |
| `<node>/list_controller_types` | (없음) | `types[]`, `base_classes[]` (모두 `controller_interface::ControllerInterface`) |
| `<node>/load_controller` | `name` | `ok`, `message` (`"loaded"` / `"load failed"`) |
| `<node>/configure_controller` | `name` | `ok`, `message` |
| `<node>/switch_controller` | `start_controllers[]`, `stop_controllers[]`, `strictness` (0 = 되는 만큼, 1 = 엄격), `start_asap`, `timeout` | `ok`, `message` (`"switched"` / `"switch failed"`) |

- 엄격(≠0): 모르는 이름이 있거나 켜기가 실패하면 **바로** `false`를 돌려준다. 이미 처리한 끄기 · 켜기는 되돌리지 않는다.
- 되는 만큼(0): 모르는 끄기는 건너뛰고, 켜기 하나가 실패해도 나머지는 계속한다. 하나라도 실패했으면 `ok=false`.
- `start_asap`과 `timeout`은 무시한다.
- C++에서는 `load_controller()`, `configure_controller()`, `switch_controller(start, stop, strictness=1)`, `state_of(name)` (없으면 `Finalized`), `controller_names()`, `state_interfaces()`, `command_interfaces()`를 바로 부를 수 있다.

### 파라미터

| 이름 | 타입 | 기본값 | 검사 | 설명 |
|---|---|---|---|---|
| `update_rate` | double | `50.0` | > 0 | 직접 소유 방식의 루프 속도(Hz). controller의 `period` = 1/값. 실행 중에 바꾸면 새 속도로 타이머를 다시 건다. 외부 방식에서는 쓰지 않는다 |
| `hardware.plugin` (ro) | string | `""` | 직접 소유 방식에서 필수 | `ControlRegistry`에 등록한 이름 |
| `controller_plugins` (ro) | string[] | `[]` | | 시작할 때 올릴 controller **이름** 목록 |
| `<name>.type` (ro) | string | (필수) | registry에 있어야 한다 | 아래 표의 타입 글자 |
| `<name>.auto_activate` (ro) | bool | `true` | | 시작할 때 켤지 |
| `<name>.*` | | | | controller마다의 파라미터 (각 문서 참고) |

### 내장 controller (`builtin_controllers()`)

| `<name>.type` | 클래스 | 차지하는 command |
|---|---|---|
| `joint_state_broadcaster/JointStateBroadcaster` | `JointStateBroadcaster` | 없음 |
| `joint_trajectory_controller/JointTrajectoryController` | `JointTrajectoryController` | 관절마다 `<joint>/position` |
| `forward_command_controller/ForwardCommandController` | `ForwardCommandController` | 관절마다 `<joint>/position` |
| `diff_drive_controller/DiffDriveController` | `DiffDriveController` | `<left>/velocity`, `<right>/velocity` |

### controller 파라미터

모든 이름 앞에 controller 이름이 붙는다(`<name>.`). (ro) = 시작한 뒤에는 읽기만 된다.

**DiffDriveController**

| 이름 | 기본값 | 설명 |
|---|---|---|
| `left_wheel`, `right_wheel` (ro) | `wheel_left_joint`, `wheel_right_joint` | 바퀴 관절 (`position` state, `velocity` command) |
| `cmd_vel_topic` (ro) | `cmd_vel` | 속도 명령 |
| `odom_topic`, `odom_frame`, `base_frame` | `odom`, `odom`, `base_footprint` | 내보내는 odometry |
| `wheel_separation`, `wheel_radius` | `0.288`, `0.033` (m, > 0) | 치수 |
| `command_timeout` | `0.5` (s, > 0) | 이보다 오래된 명령은 속도 0으로 본다 |
| `jump_threshold` | `1.0` (rad, > 0) | 한 주기에 바퀴 위치가 이보다 크게 바뀌면 쌓지 않는다 |
| `odom_publish_rate` | `20.0` (Hz, > 0) | |
| `enable_odom` | `true` | `odom_topic`을 낸다. 실행 중에 켜고 끌 수 있다 |
| `publish_tf` | `false` | `odom` → base TF도 낸다. 실행 중에 켜고 끌 수 있다 |
| `pose_covariance_diagonal`, `twist_covariance_diagonal` | `[0.001, 0.001, 1e6, 1e6, 1e6, 0.01]` | 0 이상인 값 6개. 바퀴가 서 있는 동안 twist의 x, y, yaw는 `1e-6`으로 낸다 |

내보내는 속도는 "바퀴 위치가 마지막으로 바뀐 뒤 움직인 거리 ÷ 그동안의 시간"이다. 그래서 바퀴 위치가 제어 주기보다 드물게 와도 속도가 튀지 않는다. 0.3초 동안 바뀌지 않으면 0이다.

**JointTrajectoryController**

앱은 이 클래스를 상속해서 `ControllerRegistry` 에 `joint_trajectory_controller/JointTrajectoryController` 로 등록하고, 그 레지스트리를 `ControllerManagerNode` 에 넘길 수 있다:

| 가상 함수 | 기본 | 설명 |
|---|---|---|
| `refusal(goal, start)` | `""` | 이 goal이 가면 안 되는 까닭. 까닭을 주면 `INVALID_TRAJECTORY`와 함께 aborted로 끝난다. `start`: 지금 가는 길에서 이 goal로 갈아탈 자리(`joints` 차례). 서 있는 팔이면 비어 있다. `goal`에는 이미 지난 점이 빠져 있고, 시간은 이 길이 떠나는 때부터 센다. 너무 오래 걸리면 다른 `start`로 다시 묻는다 |
| `stopped()` | `""` | 팔이 지금 따라갈 수 없는 까닭 (E-STOP, 토크 없음). goal이 도는 동안 계속, 새 goal에는 `refusal()` 앞뒤로 묻는다. 여러 스레드에서 부르고 그 가운데 하나는 제어 루프다. 짧아야 한다. 까닭을 주면 `INVALID_GOAL`과 함께 aborted로 끝나고 팔은 그 자리를 쥔다. 없으면 그런 goal이 시간이 지나 `SUCCESSFUL`로 끝난다 |
| `held(measured)` | `measured` | 팔이 멈출 때 서 있을 자리이자 궤적이 출발하는 자리. 모터가 목표보다 아래로 처지는 팔을 위한 것이다 |
| `newest_only()` | `false` | 새 goal이 돌고 있는 goal의 자리를 대신한다. ros2_controllers와 같다 |
| `needs_sender()` | `false` | goal을 보낸 App이 사라지면 goal을 취소한다 |

| 이름 | 기본값 | 설명 |
|---|---|---|
| `joints` (ro) | `[]` (필수) | 제어할 관절 |
| `action_name` (ro) | `follow_joint_trajectory` | `/`가 없으면 앞에 `<name>/`을 붙인다 |
| `state_topic` | `<name>/state` | 목표 / 실제 / 오차, 약 10 Hz |
| `command_topic` (ro) | `""` | 정하면 명령을 그 토픽에 `JointState`로 내고(`QOS_COMMAND`) command 인터페이스는 차지하지 않는다. 예: ForwardCommandController에 먹일 때 |
| `goal_time_tolerance` | `0.5` (s, ≥ 0) | 궤적이 끝난 뒤 다 된 것으로 볼 때까지 더 주는 시간 |
| `max_stamp_ahead` | `3.0` (s, ≥ 0) | `header.stamp`가 이보다 먼 앞날인 goal은 거절한다. ros2_controllers에 없는 우리 것이다: 시계가 틀리면 팔이 끝없이 기다린다 |
| `enable_state` | `true` | `state_topic`을 낸다. 실행 중에 켜고 끌 수 있다 |
| `enable_command` | `true` | `command_topic`을 낸다. 실행 중에 켜고 끌 수 있다. `command_topic`을 정했을 때만 선언된다 |

- 점과 점 사이의 위치는 직선으로 보간한다. 첫 점이 0초보다 늦으면 팔은 지금 자리에서 그 점까지 그 시간 동안 간다. 0초의 첫 점은 바로 명령이 되므로 지금 자세여야 한다.
- 궤적의 `header.stamp`는 시작하는 시각이다. controller가 있는 App의 시계로 읽고, 뜻은 ros2_controllers와 같다. 0이면 지금 시작한다. 앞날이면 그때까지 앞의 길을 그대로 가다가 (서 있던 팔은 그대로 서 있다가) 그 시각에 이어받는다. 그래서 미리 보낸 goal은 `refusal()`이 얼마나 오래 보든 제때 떠난다. 지난 시각이면 이미 지난 점은 건너뛰고 남은 첫 점으로 곧게 간다. 다만 그 구간을 원래보다 1.5배 넘게 빨리 가야 하면 너무 늦게 온 goal이라 거절한다. 모두 지났거나 `max_stamp_ahead`보다 먼 앞날이어도 거절한다. 셋 다 `INVALID_TRAJECTORY`이고, 먼 앞날과 늦은 goal의 거절은 ros2_controllers에 없는 우리 것이다. goal은 왔을 때 보고, 떠날 때 다시 보지는 않는다. 기다리는 동안에도 새 goal, 취소, `stopped()`가 늘 이긴다. 새 goal을 받아들이면 앞의 goal은 바로 취소로 끝나지만, 팔은 그 시각까지 앞의 길을 간다. `command_topic`을 쓰면 stamp는 0으로 둔다: 그 토픽을 받는 쪽에는 따로 시간 제한이 있다.
- controller가 켜져 있지 않으면 goal을 거절한다. 빈 궤적, 빠진 관절, 개수가 맞지 않는 position, 거꾸로 가는 시간은 `INVALID_TRAJECTORY`로 끝난다.
- **도착했는지는 보지 않는다**: 궤적 시간에 파라미터 `goal_time_tolerance`를 더한 시간이 지나면 `SUCCESSFUL`로 끝난다. goal 안의 `path_tolerance`, `goal_tolerance`, `goal_time_tolerance`는 쓰지 않는다.
- goal은 하나씩 차례로 돈다. 새 goal은 돌고 있는 것이 끝날 때까지 기다린다. 바꾸려면 돌고 있는 것을 먼저 취소한다. `newest_only()`면 `refusal()`이 새 goal을 보는 동안 돌던 goal이 그대로 간다. 받아들이면 보기 시작한 지 0.03초 뒤(오래 걸리면 더 뒤)에 `start`였던 바로 그 자리에서 멈추지 않고 이어받고, 앞의 것은 `INVALID_GOAL`과 함께 취소로 끝난다 (ros2_controllers는 코드는 같고 상태가 aborted다). 거절하면 돌던 것이 끝까지 간다. ros2_controllers와 같다. 그래서 긴 길을 보내는 앱은 새 goal이 거절되면 직접 취소해야 한다. "지금 자리"를 새 goal로 보내 세우는 방법은 믿으면 안 된다. 그 goal도 거절될 수 있다. 취소를 쓴다. 길을 받아들인 뒤에 둘레가 바뀐 것(사람, 책상, 벨트의 물건)은 그 길에 다시 검사하지 않는다. 거의 같이 온 goal들은 늘 마지막으로 받은 것이 이긴다. 보는 동안 그 goal을 취소하거나, E-STOP 같은 `stopped()`, 하드웨어의 끊김, 꺼짐이 오면 팔이 서고 새 goal은 가지 않는다. 다 보기 전에 까닭이 풀려도 그렇다. 돌던 goal만 취소되거나 그것을 보낸 App만 사라지면 팔이 서고, 새 goal은 받아들여지면 팔이 선 자리에서 출발한다. 아직 볼 차례를 기다리는 goal을 취소하면 그것만 가지 않는다. 팔은 가던 길을 계속 간다.
- 취소: 팔은 그 순간의 자세를 유지한다 (`held()`).
- goal을 보낸 App이 사라져도 goal은 끝까지 간다. `needs_sender()`면 취소된다.
- goal이 돌거나 기다리는 중에 꺼지면(`switch_controller` stop): `INVALID_GOAL`과 함께 취소로 끝난다. ros2_controllers는 코드는 같지만 상태가 aborted다.
- `read()`가 처음 `true`를 돌려주기 전에는 자세를 모른다. 그동안 controller는 아무 명령도 내지 않고 goal도 거절한다. 그 뒤에는 읽은 자세를 유지한다.
- 하드웨어를 잃으면(`read()`가 `false`, 예: 케이블이 빠짐) 돌던 goal과 기다리던 goal이 같은 식으로 끝나고 새 goal은 거절된다. 하드웨어가 돌아오면 controller는 그때의 팔 자세를 유지하고 바로 새 goal을 받는다. 예전 궤적을 이어서 하지는 않는다. ros2_control은 이때 controller를 끄고 누가 다시 켜 줄 때까지 둔다. 여기의 다른 controller들은 계속 돈다: `DiffDriveController`는 다음 `cmd_vel`을 따른다.

**ForwardCommandController**

| 이름 | 기본값 | 설명 |
|---|---|---|
| `joints` (ro) | `[]` (필수) | 명령할 관절 |
| `command_topic` (ro) | `arm_joint_command` | `JointState`. `name`으로 맞추고, `name`이 비었으면 차례로 맞춘다 |

메시지는 그 안에 든 관절만 바꾸고, 나머지는 마지막 명령을 유지한다. 켜진 뒤로 명령을 한 번도 못 받은 관절에는 쓰지 않는다(관절 4개짜리 팔 명령이 그리퍼를 0으로 움직이지 않는다).

## 쓰는 예

### ① 직접 소유 방식 (테스트 · 시뮬레이터)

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

### ② 외부 방식 (진짜 로봇 앱, `recycling-ws` 엔진과 같은 방식 (srf-examples))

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

### 내 Control 만들기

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

### 내 controller 만들기

`Controller`를 상속해서 `update()` · `type()`을 만든다(필요하면 `on_init` · `on_configure` · `on_activate` · `on_deactivate` · `on_cleanup`, `command_interface_names()`도). 그다음 `builtin_controllers()`가 돌려준 registry에 `add`하고, 그 registry를 생성자의 마지막 인자로 넘긴다. `on_init(ControllerContext&)` 안에서는 `context.node->declare_parameter(context.name + ".x", …)`, `context.state("j/position")`, `context.command("j/position")`을 쓴다.

## ROS 2 ros2_control과 같은 점 · 다른 점

| | ros2_control | SRF |
|---|---|---|
| 하드웨어 | `hardware_interface::SystemInterface` + URDF의 `<ros2_control>` 태그 | `Control` + `ControlRegistry`(직접 소유), 또는 `Control&`를 바로 넘긴다. URDF 태그 없음 |
| 인터페이스 값 | 핸들 (빌려 쓰는 인터페이스) | 함께 쓰는 `shared_ptr` + atomic |
| controller 타입 이름 | `joint_trajectory_controller/JointTrajectoryController` … | **같다** |
| 서비스 | list / load / configure / switch / unload / list_hardware … | **5개: list_controllers · list_controller_types · load · configure · switch** |
| 차지하기 | 켜진 controller에게 인터페이스를 빌려준다 (다른 것은 접근할 수 없다) | 켤 때 이름이 겹치는지만 본다. 모든 controller가 모든 인터페이스를 볼 수 있다 |
| 수명 주기 | rclcpp_lifecycle (cleanup으로 unconfigured로 돌아갈 수 있다) | 상태 4개, cleanup은 사라질 때만, unload 없음 |
| 하드웨어마다의 속도 | update_rate 하나 (요즘 버전은 하드웨어마다 정할 수 있다) | DeviceManager로 Control마다 읽기 / 쓰기 주기를 정한다 |

## 주의할 점과 한계

- 차지하기는 **약속일 뿐이다**. controller는 `ControllerContext`로 모든 인터페이스를 받으므로, `command_interface_names()`에 적지 않은 인터페이스에 쓰는 것을 막지 못한다.
- `load_controller` 서비스로 새 controller를 올리려면 `<name>.type` 같은 파라미터가 **생성자의 파라미터 맵에 미리 들어 있어야** 한다(없으면 빈 값으로 선언되고 올리기가 실패한다).
- 외부 방식에서는 ControllerManagerNode가 생성자에서 `export_*_interfaces()`를 부른다. 그래서 `Control`은 `start()` 전에도 인터페이스를 내놓을 수 있어야 한다(DeviceManager의 `start()`는 그 뒤에 불린다).
- 직접 소유 방식의 갱신은 노드 타이머(executor 스레드)에서 돌기 때문에 실시간을 보장하지 않는다. 진짜 하드웨어에서는 외부 방식을 쓴다.

## 관련 문서

- [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md) (srf-engine)
- [moveit](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/README_KO.md) — JTC로 궤적을 보낸다
- [nav2](https://github.com/dooboostore-robotics/srf-nav/blob/main/docs/nav2/README_KO.md) — `cmd_vel`을 만든다
- [diff_drive_odometry](https://github.com/dooboostore-robotics/srf-localization/blob/main/docs/diff_drive_odometry_KO.md) (srf-localization) — `joint_states`만으로 odometry를 계산하는 독립 노드

## 소스

- [`include/srf_control/`](../include/srf_control/) — `controller.hpp` · `nodes/controller_manager_node.hpp` · `controllers/`
- [`src/`](../src/) — 구현. `builtin_controllers()`는 `nodes/controller_manager_node.cpp`에 있다
- [`tests/`](../tests/) — `test_control.cpp` (controller manager와 controller)
