[English](joint_state_broadcaster.md) · 한국어

# joint_state_broadcaster — 관절 상태 내보내기

> **한 줄로**: 하드웨어의 `<joint>/position` state 인터페이스를 (있으면 `velocity` · `effort`도) 모아, 갱신할 때마다 `joint_states`(`sensor_msgs/JointState`)로 낸다.

## 언제 쓰나

- 거의 언제나. `robot_state_publisher`(TF), `move_group`, 뷰어가 모두 `joint_states`를 읽는다.

## 흐름도

```mermaid
flowchart LR
  P{"joints 파라미터가<br/>비었나?"} -- 예 --> A["이름이 '/position'으로 끝나는<br/>state interface 전부"]
  P -- 아니오 --> B["joints에 적힌 차례대로 '&lt;j&gt;/position'<br/>(없으면 on_init 실패)"]
  A & B --> ACT["on_activate:<br/>관절마다 '/velocity' · '/effort'를 찾는다"]
  ACT --> U["갱신할 때마다 JointState를 낸다<br/>name · position (+velocity · effort)"]
```

## 동작

- **관절 고르기 (`on_init`)**: `joints`를 정했으면 그 차례를 쓴다. 아니면 하드웨어가 내놓은 `…/position` 인터페이스를 모두(이름순) 쓴다. 하나도 없으면 실패한다.
- **velocity · effort (`on_activate`)**: 관절마다 `<j>/velocity`와 `<j>/effort`를 찾는다. **관절 하나라도** 갖고 있으면 배열을 채우고, 없는 관절에는 `NaN`을 넣는다. 아무 관절에도 없으면 배열을 비워 둔다.
- **내보내기 (`update`)**: 켜져 있는 동안 controller manager의 한 주기마다 한 번, `header.stamp = time`. 내보내는 속도를 정하는 파라미터는 없다(= `update_rate` 또는 control hook의 주기).
- command 인터페이스를 쓰지 않으므로 다른 controller와 충돌하지 않는다.

## 인터페이스

### 토픽

| 방향 | 이름 | 타입 | QoS |
|---|---|---|---|
| 출력 | `joint_states` (고정) | `sensor_msgs/JointState` | `QOS_DEFAULT` |

### 파라미터 (`<name>.` 뒤에 붙고, ControllerManagerNode 노드에 선언된다)

| 이름 | 타입 | 기본값 | 설명 |
|---|---|---|---|
| `type` (ro) | string | (필수) | `joint_state_broadcaster/JointStateBroadcaster` |
| `joints` (ro) | string[] | `[]` | 비우면 모든 position 인터페이스 |
| `enable_joint_states` | bool | `true` | `joint_states`를 낸다. 실행 중에 켜고 끌 수 있다 |

### state / command 인터페이스

| 읽는 것 | 쓰는 것 |
|---|---|
| `<j>/position` (필수), `<j>/velocity` · `<j>/effort` (있으면) | 없음 |

## 쓰는 예

```cpp
#include "srf_control/nodes/controller_manager_node.hpp"

// the parameters of the ControllerManagerNode
std::map<std::string, srf_engine::ParamValue> parameters = {
    {"controller_plugins", std::vector<std::string>{"joint_state_broadcaster", /* … */}},
    {"joint_state_broadcaster.type", std::string("joint_state_broadcaster/JointStateBroadcaster")},
    // omit joints and both arm and wheel joints are published
};
```

## ROS 2 ros2_control과 같은 점 · 다른 점

- **같다**: 타입 이름, `joints`를 비우면 모든 관절, `joint_states` 토픽.
- **다르다**: `interfaces`, `map_interface_to_joint_state`, `use_local_topics` 파라미터가 없고 `dynamic_joint_states`를 내지 않는다. 토픽 이름은 고정이다.

## 주의할 점과 한계

- 내보내는 속도 = 제어 속도다. 100 Hz로 돌리면 `joint_states`도 100 Hz다.
- `joints`를 비우면 차례는 인터페이스 이름순(사전 순)이다.

## 관련 문서

- [control 개요](control_KO.md) · [노드 목록](https://github.com/dooboostore-robotics/srf-engine/blob/main/docs/nodes/README_KO.md) (srf-engine) · [move_group](https://github.com/dooboostore-robotics/srf-manipulation/blob/main/docs/moveit/move_group_KO.md)

## 소스

- [`include/srf_control/controllers/joint_state_broadcaster.hpp`](../include/srf_control/controllers/joint_state_broadcaster.hpp)
- [`src/controllers/joint_state_broadcaster.cpp`](../src/controllers/joint_state_broadcaster.cpp)
