[English](architecture.md) · 한국어

# 구조

> **요약**: 하드웨어와 controller는 서로를 직접 부르지 않는다. `Control`이 이름 붙은 atomic 값을 들고 있고, controller가 그 값을 읽고 쓰며, 루프 하나가 읽기 → controller → 쓰기를 돌린다. 쓰는 법, 서비스, 파라미터 전부는 [control](control_KO.md)에 있다.

## 부품

```mermaid
flowchart TB
    CM["ControlManager<br/>루프"] -- "read() · write()" --> CTL["Control<br/>장치마다 하나"]
    CM -- "hook: update(time, period)" --> CMN["ControllerManagerNode"]
    CTL --- V["state · command 인터페이스<br/>함께 쓰는 atomic 값"]
    CMN -- "update()" --> K["켜져 있는 controller"]
    K --- V
    SRV["서비스<br/>list · load<br/>configure · switch"] --> CMN
```

이 그림은 진짜 로봇에서 쓰는 외부 방식이다. 직접 소유 방식에는 `ControlManager`가 없고, `ControllerManagerNode`의 타이머가 읽기 · 갱신 · 쓰기를 모두 한다([두 가지 실행 방식](control_KO.md#두-가지-실행-방식)).

| 부품 | 코드 | 하는 일 |
|---|---|---|
| 인터페이스 | `StateInterface`, `CommandInterface` (`control.hpp`) | 이름 붙은 `std::atomic<double>` 하나씩. 하드웨어와 controller가 함께 쓴다 |
| 하드웨어 | `Control`, `ControlRegistry` (`control.hpp`) | 장치 → state, command → 장치로 값을 옮긴다. 프로젝트나 드라이버 저장소가 만든다 |
| 루프 | `ControlManager` (`control_manager.hpp`) | `Control`마다 정해진 읽기 · 쓰기 주기로 부르고, 그 사이에 hook을 부른다 |
| 관리자 | `ControllerManagerNode` (`nodes/controller_manager_node.hpp`) | controller를 올리고, 설정하고, 바꿔 끼운다. 같은 command를 쓰는 controller 둘이 함께 켜지는 것은 막는다 |
| controller | `Controller`와 `controllers/`의 네 가지 | 토픽과 액션을 command로, state를 토픽으로 바꾼다 |

## 스레드

| 일 | 스레드 |
|---|---|
| 루프, 실제 시간 | `ControlManager`의 스레드 하나, steady clock 기준 |
| 루프, 시뮬레이션 시간 | 자기 스레드가 없다. 시간을 진행시키는 스레드에서 돈다 |
| 루프, 직접 소유 방식 | srf-engine의 executor (노드의 타이머) |
| `cmd_vel`, `arm_joint_command` | srf-engine의 executor |
| 관리자의 서비스 | 부른 쪽의 스레드 |
| trajectory goal | 액션 서버의 작업 스레드. 궤적을 넘겨주고 기다리기만 한다 |

`ControllerManagerNode`의 mutex 하나가 controller들을 지킨다. 그래서 갱신 도중에 controller가 바뀌는 일이 없고, controller를 올리거나 바꾸는 동안 루프는 기다린다. `ControlManager`는 한 주기 동안 자기 mutex를 잡고 있어서 `add`와 `remove`는 그 주기가 끝나기를 기다린다. hook 안에서는 이 둘을 부르지 않는다.

## 흐름

루프의 한 주기다. 각 단계는 자기 주기가 되었을 때만 돈다:

```mermaid
sequenceDiagram
    participant L as ControlManager
    participant H as Control
    participant M as ControllerManagerNode
    participant C as 켜져 있는 controller
    L->>H: read(time, period)
    Note over H: 장치 → state interface
    L->>M: hook: update(time, period)
    M->>C: update(now, period)
    Note over C: state → command interface
    L->>H: write(time, period)
    Note over H: command interface → 장치
    opt 한 단계가 실패하면
        Note over L: 횟수를 세고 계속한다<br/>(읽기 실패: 팔 궤적이 끝난다)
    end
```

`JointTrajectoryController`의 trajectory goal 하나:

```mermaid
sequenceDiagram
    participant A as 액션 클라이언트
    participant W as 액션 서버
    participant U as update()
    A->>W: goal
    alt controller가 켜져 있지 않다
        W-->>A: 거절
    else 궤적이 잘못되었다
        W-->>A: INVALID_TRAJECTORY
    else
        W->>U: 궤적
        loop 매 주기
            Note over U: 보간해서 command를 쓴다
            W-->>A: feedback, 1초에 많아야 10번
        end
        alt 궤적 시간 + goal_time_tolerance가 지났다
            Note over U: 마지막 점을 유지한다
            W-->>A: SUCCESSFUL
        else 취소
            Note over U: 지금 자세를 유지한다
            W-->>A: 취소됨
        else controller가 꺼졌거나 하드웨어를 잃었다
            W-->>A: 취소됨, INVALID_GOAL
        end
    end
```

## 상태

controller는 `unconfigured`, `inactive`, `active`, `finalized` 가운데 하나다(`ControllerManagerNode::State`). `active`인 것만 갱신된다. 상태 그림과 바꿔 끼우는 규칙은 [controller 수명 주기](control_KO.md#controller-수명-주기)에 있다.

## 메시지

이 저장소는 메시지 타입을 새로 정의하지 않는다. [srf-engine](https://github.com/dooboostore-robotics/srf-engine)의 것을 쓴다: `JointState`, `Twist`, `Odometry`, `TFMessage`, `msgs::control`의 `FollowJointTrajectory`와 `JointTrajectoryControllerState`, 그리고 서비스용 `msgs::controller_manager_msgs`.
