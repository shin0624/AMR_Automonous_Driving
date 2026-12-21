# AMR 자율주행 디지털 트윈 시뮬레이션 개발 명세서
**문서 버전:** v0.1  
**작성일:** 2026-12-20  
**대상:** Unity 6 / C# / VS Code Codex Agent  
**목적:** 개발자가 구축 중인 Unity 공장 디지털 트윈 프로젝트에서 AMR 자율주행 기능을 단계적으로 구현하고 검증하기 위한 개발 가이드 및 에이전트 작업 지침.

---

## 0. Codex 에이전트에게

이 문서는 프로젝트의 **개발 의도, 요구사항 및 초기 설계 기준**이다. 실제 프로젝트에 이미 구현된 기능이나 확정된 제원을 의미하지 않는다. 문서가 프로젝트 코드와 충돌하는 경우 임의로 전체 구조를 변경하지 말고, 현황과 충돌 지점, 대안을 개발자에게 설명한다.

### 작업 원칙

1. 작업 시작 시 프로젝트 루트 및 기존 AGENTS.md, README, Packages/manifest.json, ProjectSettings/ProjectVersion.txt, Assets 내 관련 소스와 Prefab/Scene 구조를 확인한다.
2. 현재 Unity 버전, AI Navigation 설치 여부, 기존 AMR 및 Digital Worker 구현, Tag/Layer, 물리 충돌 설정을 파악한 후 변경 계획을 제안한다.
3. 기존 디지털 트윈 환경, 설비 모델, 워커 애니메이션, 관리자 클래스, 데이터 연동 구조를 보존한다. 불필요한 싱글톤, 외부 라이브러리, 네트워크 서버, UI 프레임워크를 추가하지 않는다.
4. 이 문서의 모듈 및 경로는 권장안이다. 프로젝트의 기존 코딩 규칙에 맞추고, 동일 역할 클래스가 이미 있으면 재사용한다.
5. 작은 단위로 구현하고 컴파일 오류, API 호환성, Inspector 필수 참조 누락, 테스트 결과를 확인한다.
6. Unity Editor 테스트 실행이 불가능한 경우 이를 명확히 표시하고 개발자가 수행할 검증 절차를 남긴다. 테스트하지 않은 기능을 구현 완료 또는 검증 완료로 보고하지 않는다.
7. 기존 파일을 수정하기 전 변경 범위를 확인하고, Scene/Prefab 직렬화 파일 및 패키지 변경은 특히 보수적으로 수행한다. 필요한 설정을 자동화할 수 없다면 Editor에서 수행할 절차를 설명한다.
8. 초기 버전에서는 NavMesh 기반 단일 AMR 자율주행을 우선 구현한다. DWA, ROS 2, 강화학습, 다중 AMR 관제는 후속 단계이며 개발자가 요청하기 전 선행 구현하지 않는다.

## 1. 개발 목표

Unity 기반 제조공장 디지털 트윈 환경에서 AMR(Autonomous Mobile Robot)이 임의의 목적지까지 자동으로 이동하고, 실제 Play Mode 중 변화하는 환경을 감지하여 감속, 정지, 양보, 국소 회피, 전역 경로 재탐색을 수행하는 시뮬레이션을 개발한다.

### 1.1 초기 버전(MVP) 구현 목표

- [REQ-01] 고정 설비 및 벽, 이동 가능 지면을 기반으로 NavMesh를 구축한다.
- [REQ-02] 지정된 목적지 좌표 또는 Transform까지 이동 가능한 경로를 계산한다.
- [REQ-03] Play Mode에서 동적으로 배치·이동·제거되는 장애물과 Digital Worker를 탐지한다.
- [REQ-04] 감속/정지 영역 진입 및 예상 진행 경로의 충돌 위험에 따라 주행 상태를 변경한다.
- [REQ-05] 일시적인 차단이 해소되면 자동으로 이동을 재개한다.
- [REQ-06] 지속적으로 차단된 경로에 대해서는 다른 통로로 전역 경로를 재탐색한다.
- [REQ-07] 대체 경로가 없는 경우 실패를 정상적으로 처리하고, 대기 및 재시도할 수 있다.
- [REQ-08] 목적지에 도착하면 운송 임무 종료 이벤트를 발생시킨다.
- [REQ-09] 현재 경로, 센서 영역, 탐지 객체, 주행 상태를 Scene 또는 Game View에서 확인할 수 있게 한다.
- [REQ-10] 시뮬레이션 이벤트와 주요 이동 지표를 기록한다.

### 1.2 비목표 및 범위

- 실제 AMR 하드웨어의 안전 제어, SLAM, 센서 노이즈 모델링, 실물 LiDAR 연동은 MVP 범위가 아니다.
- 특정 학습 데이터나 신경망 기반 경로 추론을 요구하지 않는다. 본 명세의 실시간 추론은 환경 상태에 기반한 알고리즘 경로 계획 및 의사결정을 의미한다.
- 실제 산업 안전 인증을 만족하는 제어 시스템이 아니다.
- 공장 전체 MES/ERP 또는 다중 로봇 최적 배차 시스템 구축은 후속 범위다.

## 2. 기술 스택 및 설계 결정

| 구분 | MVP | 확장 |
|---|---|---|
| 실행 환경 | Unity 6, C#, Play Mode | 기존 디지털 트윈 빌드 환경 |
| 전역 경로 탐색 | Unity AI Navigation: NavMeshSurface, NavMeshAgent | 독립 Global Planner / D* Lite |
| 국소 회피 | NavMeshAgent 내장 avoidance + 센서 기반 판단 | DWA, ORCA 등 |
| 환경 인식 | Unity Physics: SphereCast, OverlapSphere, 선택적 Raycast/BoxCast | 2D 가상 LiDAR, occupancy grid |
| 상태 제어 | FSM | 계층형 FSM 또는 Behavior Tree |
| 이동 제어 | NavMeshAgent 단독 위치·회전 제어 | 운동학/물리 기반 controller |
| 지정 경로 | 미사용(선택적 Unity Splines) | 도킹, 지정 통로, 충전소 접근 |
| 시각화 | Gizmos, Debug.DrawLine, LineRenderer | 기존 모니터링 UI 연계 |
| 데이터 기록 | Unity 이벤트 및 CSV/JSON 선택 | 외부 관제 및 분석 |

패키지 버전은 실제 Editor 버전에 맞추고 기존 manifest에 설치되어 있는 버전을 우선 사용한다. 렌더 파이프라인은 프로젝트 기존 설정을 유지한다.

### 2.1 NavMesh vs Spline

- **NavMesh:** 이동 가능 면을 기반으로 복수의 통로를 탐색한다. 자유로운 경로 계획과 동적 장애물 우회가 핵심인 AMR에 적합하다.
- **Spline:** 사전에 정해진 곡선 경로 추종에 적합하다. 경로 자체에 장애물 탐색, 우회 또는 그래프 탐색 기능이 자동으로 제공되는 것은 아니다.
- **결정:** MVP는 NavMesh 방식으로 통일한다. Spline 적용이 필요해질 경우 지정 통로, 도킹, 적재 및 하역 지점 정밀 접근에 한해 명시적인 모드 전환으로 구현한다. 두 방식이 동시에 같은 Transform을 제어하지 않도록 한다.

## 3. 시스템 아키텍처

```mermaid
flowchart TD
    M[Mission Manager] --> G[Global Planner - NavMesh]
    ENV[Unity Environment - colliders and agents] --> S[Virtual Sensor]
    G --> D[AMR Controller - FSM]
    S --> L[Local Planner - risk and avoidance]
    L --> D
    D -->|persistent blockage| G
    D --> C[Motion Controller]
    C --> A[AMR Object]
    A --> S
    D --> E[Simulation Logger and Events]
    G --> V[Path and Sensor Visualizer]
    S --> V
```

### 3.1 모듈별 책임 및 입출력

| 모듈 | 입력 | 출력 및 책임 |
|---|---|---|
| MissionManager | 목적지, 임무 요청 | 임무 ID, 유효 목표 좌표, 임무 완료/실패 |
| GlobalPlanner | 현재 위치, 목표, NavMesh 상태 | 경로 요청 결과, PathStatus, 경로 코너, 대체 경로 |
| VirtualSensor | 센서 위치, 진행 방향, LayerMask | 감지 객체, 거리, 유형, 상대 위치, 선택적 상대속도 |
| LocalPlanner | 센서 결과, 현재 주행 방향, 경로, 속도 | 위험 수준, 감속/정지 요구, 재탐색 요청 조건 |
| AMRController | 임무, 경로 상태, 위험 판단 | FSM 전이, 제어 명령, 경로 재계산 요청 |
| MotionController | 원하는 속도, 정지/재개 명령 | NavMeshAgent의 이동 제어 |
| SimulationLogger | 상태 변화, 위치, 임무 이벤트 | 주행 이력, 소요시간 및 KPI |
| DebugVisualizer | 경로, 센서, 상태 | 경로선, 센서 영역 및 위험 상태 표시 |

MVP에서 GlobalPlanner와 MotionController는 동일 AMR의 NavMeshAgent를 참조한다. 국소 방향 계산은 NavMeshAgent에 위임하고, LocalPlanner가 위험 기반 속도 및 정지 결정을 제공한다. 이후 외부 경로 추종 알고리즘을 적용할 수 있도록 인터페이스를 분리한다.

## 4. Unity Scene 및 Prefab 설계

권장 구조이며 기존 Scene 계층 구조를 변경하라는 의미는 아니다.

```text
SimulationScene
├── Environment
│   ├── Floor
│   ├── FactoryEquipment
│   ├── Walls
│   └── NavigationSurface
├── Robots
│   └── AMR_01
│       ├── AMR_Model
│       ├── SensorOrigin
│       └── WheelMeshes
├── DigitalWorkers
│   ├── Worker_01
│   └── Worker_02
├── DynamicObstacles
│   ├── Pallet
│   └── Box
├── Destinations
│   ├── LoadingPoint
│   ├── UnloadingPoint
│   └── ChargingStation
└── SimulationManager
```

| 대상 | 구성 | 주의사항 |
|---|---|---|
| NavigationSurface | NavMeshSurface | 고정 바닥·설비만 수집하도록 설정 |
| 이동 바닥 | Collider 또는 렌더 지오메트리 | NavMeshSurface의 Use Geometry와 일치 |
| 고정 벽/설비 | Collider 및 고정 NavMesh 빌드 지오메트리 | 이동 영역에 포함되지 않도록 확인 |
| AMR | NavMeshAgent, 차체 Collider, AMRController, VirtualSensor | Agent가 위치·회전 제어의 유일한 주체 |
| Digital Worker | Collider + 기존 이동 컨트롤러, 필요 시 NavMeshAgent 또는 NavMeshObstacle | 동일 객체에서 활성 Agent와 Obstacle을 동시에 사용하지 않음 |
| 동적 적재물 | Collider + NavMeshObstacle | Carving 적용 여부 설정 |
| 목적지 | Transform | NavMesh 위 또는 유효 위치 인접 지점 |
| SimulationManager | MissionManager, Logger 등 | 기존 관리자 구조 재사용 가능 |

NavMeshSurface는 고정된 환경 지오메트리만 포함하도록 Layer를 지정하고 AMR/Worker/동적 장애물이 초기 Bake에 포함되지 않게 한다. 일반 Collider만 있는 오브젝트는 Physics 센서에는 탐지되지만 NavMeshAgent의 회피 및 경로 탐색에 자동 등록된다고 가정하지 않는다.

NavMeshAgent 주도 방식에서 비운동학 Rigidbody, Root Motion, 직접 Transform 이동 스크립트와 동시에 이동을 제어하지 않는다. Rigidbody가 기존 충돌/이벤트 시스템상 필요하다면 프로젝트 설정을 확인하고 운동학적 구성을 검토한다. 실제 충돌 테스트는 기존 게임 물리 설정에 맞추어 수행한다.

### 4.1 Tag 및 Layer

| 유형 | 권장 Layer | 권장 Tag | 의미 |
|---|---|---|---|
| 바닥 | Ground | Ground | 주행 가능 영역 |
| 고정 설비 | StaticObstacle | Equipment | 고정 이동 불가 영역 |
| 동적 물체 | DynamicObstacle | Obstacle | 박스, 적재물 |
| 작업자 | Human | Worker | Digital Worker |
| AMR | Robot | AMR | 자기 자신 및 다른 로봇 |
| 목적지 | Destination | Target | 목표 위치 |

- LayerMask로 Physics 쿼리 대상을 제한한다. Ground, Destination, AMR 자기 자신의 Collider는 센서 대상에서 제외한다.
- Robot Layer는 다른 AMR 검출을 위해 포함할 수 있으며 자기 자신 및 하위 Collider는 개별적으로 제외한다.
- Tag는 선택적 보조 분류 기준이다. 기존 태그를 변경하기보다는 Layer 또는 식별용 컴포넌트로 분류할 수 있다.
- 여러 자식 Collider를 가진 객체는 루트 기준 ID로 중복 제거한다.
- Tag/Layer가 존재하는지 확인 후 설정한다. Collider trigger 포함 여부를 명시한다.

## 5. 전역 경로 탐색 및 동적 장애물 처리

### 5.1 NavMesh 구축

1. Package Manager의 AI Navigation 패키지 설치 여부를 확인한다.
2. NavMeshSurface 추가 후 Agent Type, Included Layers, Collect Objects, Use Geometry를 프로젝트에 맞게 설정한다.
3. AMR 실제 모델 외곽과 통로 폭을 분석해 agent radius, height, step height, slope 설정을 조정한다.
4. NavMesh를 Bake하고 최소 두 개의 우회 통로가 포함된 테스트 환경을 구성한다.
5. AMR Spawn 위치와 목적지 주변을 NavMesh.SamplePosition으로 검증한다. 샘플 반경을 작게 제한하고 다른 층/벽 너머의 위치로 잘못 투영되는지 검사한다.
6. 목적지 요청 시 NavMeshAgent가 활성화되어 있고 isOnNavMesh인지 확인한다.

### 5.2 경로 계산

- NavMeshAgent.SetDestination()으로 경로 요청을 수행한다.
- 반환값은 요청 수락 여부이며 경로 연결 보장이 아니다.
- pathPending이 false가 될 때까지 결과를 확정하지 않는다.
- pathStatus가 PathComplete일 때만 목적지까지 완전한 경로가 확보된 것으로 간주한다.
- PathPartial/PathInvalid는 BLOCKED 상태 또는 정책에 따른 재시도로 처리한다.
- remainingDistance가 유한하며 pathPending이 false이고, 완전한 경로가 유효하고, 실제 목표 근접 조건을 충족할 때에만 도착을 선언한다.
- 경로 요청은 새 임무, 경로 무효화, 지속적 차단 또는 목표 변경 시 수행한다. 매 프레임 SetDestination을 반복하지 않는다.

### 5.3 장애물 종류에 따른 갱신

| 상황 | 처리 |
|---|---|
| 벽/설비 | NavMesh Bake 시 반영 |
| 이동 중인 작업자 | Collider 센서 + Agent/Obstacle 국소 회피. 지나가면 주행 재개 |
| 배치된 적재물 | NavMeshObstacle.carving=true, 기본적으로 정지 상태에서 carving 활용 |
| 통로 전체가 차단됨 | carving 반영 후 경로 재요청, 다른 통로로 이동 |
| 물체 제거 | NavMesh 갱신 이후 재탐색 또는 정상 복귀 |
| 공장 전체 지형 변경 | 필요한 경우 별도 NavMesh 갱신 정책 검토; MVP 기본 방식 아님 |

주의: Carving은 즉시 반영된다고 가정하지 않는다. 움직임/정지 판정 시간과 NavMesh 갱신 지연이 존재할 수 있으므로, 일정 주기마다 경로를 다시 평가한다. 센서 감지는 carving 반영 전에도 작동해야 한다.

작업자를 매 프레임 carving 대상으로 처리하면 불필요한 NavMesh 변화가 발생할 수 있다. 일시적 교차 작업자는 우선 정지/양보 또는 내장 회피로 처리하고, 계속 통로를 막는 작업자의 전역 우회까지 요구할 경우 별도 동적 차단 정책을 설계한다. 단순히 SetDestination을 다시 호출하는 것만으로 carving이나 탐색 비용이 반영되지 않은 장애물을 우회할 수 있다고 가정하지 않는다.

## 6. 가상 센서 및 위험 판단

### 6.1 센서 설계

- **전방 SphereCast:** 진행 방향을 중심으로 장애물까지 거리 측정. 정면 방향은 속도 벡터 또는 steeringTarget 기반 방향을 우선하며 정지 상태에선 차체 전방을 사용한다.
- **OverlapSphere:** 센서 근처 사람/로봇/동적 물체 탐지 및 초기 중첩 보완.
- **선택적 BoxCast:** 사각 차체의 폭과 이동 방향을 반영한 swept volume 검사.
- **선택적 Raycast fan:** 가상 LiDAR 및 디버그 시각화.
- 센서 높이 및 반경을 모델 구조에 맞추고 차체를 빠져나간 origin, 차체 전방 거리 기준을 일관되게 적용한다.
- 감지 객체의 Collider.ClosestPoint 등으로 차체와 장애물 간 근접성을 평가한다. 단순 Transform 중심 거리만 사용하지 않는다.
- OverlapSphere로 감지된 모든 객체를 무조건 위험 대상으로 취급하지 않는다. 현재 이동 방향 및 예상 경로와의 관계를 함께 판정한다.
- Physics 쿼리는 LayerMask와 trigger 처리 정책을 명시하고 필요하면 재사용 버퍼(NonAlloc 계열 API)를 사용한다.

### 6.2 탐지 데이터 계약(개념)

```csharp
public enum ObstacleKind { Unknown, Equipment, Object, Worker, Robot }
public enum RiskLevel { Clear, Caution, Stop }
```

ObstacleInfo 데이터에는 다음 필드를 포함할 수 있다.

| 필드 | 의미 |
|---|---|
| ObjectId | 중복 제거 및 추적을 위한 식별자 |
| Kind | 작업자, 설비, 적재물, AMR 등 |
| WorldPosition | 월드 좌표 |
| ClosestPoint | 차체와 가까운 장애물 표면 좌표 |
| Distance | 일관된 기준의 장애물 거리 |
| IsInTravelCorridor | 진행 방향 및 예상 이동 구간과 겹치는지 |
| EstimatedVelocity | 선택; 거리 변화 또는 이전 위치 차분을 이용한 속도 |
| Timestamp | 시뮬레이션 시간 |

### 6.3 초기 설정값(ScriptableObject 또는 Inspector)

| 설정 | 초기값 | 단위 |
|---|---:|---|
| AMR 차체 길이·폭(가정) | 0.8 × 0.6 | m |
| 최대 속도 | 1.2 | m/s |
| 최대 가속도 | 0.8 | m/s² |
| 감속 속도 | 0.4 | m/s |
| 센서 범위 | 3.0 | m |
| 감속 판단 거리 | 2.0 | m |
| 정지 판단 거리 | 1.0 | m |
| 센서 샘플 주기 | 0.05 | s (20 Hz 목표) |
| 재탐색 최소 간격 | 0.5~1.0 | s |
| 지속 차단 판단 시간 | 2.0 | s |
| 위험 해제 안정화 시간 | 0.3~0.5 | s |
| 도착 허용 오차 | 0.15 | m |

**가정 및 검증 조건:** 위 값은 시뮬레이션을 시작하기 위한 예시이며 실제 AMR 제원이나 산업 안전 규격값이 아니다. Unity 월드 1 unit=1 m를 기준으로 하며, 모델의 스케일·차체 외곽·가속도·프레임 지연에 맞춰 조정한다. NavMesh Agent Radius는 차체의 회전 시 최대 외곽과 여유를 고려해서 Bake와 일치시킨다. 감속 거리 > 정지 거리, 센서 범위 >= 감속 거리 등의 유효성 검사를 추가한다.

정지 거리 고도화 시 속도 기반 모델을 참고할 수 있다.

```text
d_stop = v * t_response + v² / (2 * a_brake) + d_margin
```

v: 상대 상황을 고려한 주행속도, t_response: 센서/판단 지연, a_brake: 양의 제동 감속도, d_margin: 여유 거리. 이는 단순 모델이며 실제 제동/안전 검증을 대신하지 않는다.

## 7. 상태 머신(FSM)과 주행 정책

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Planning: 임무 지정
    Planning --> Moving: 완전한 경로 및 위험 없음
    Planning --> Stopped: 경로 확보 / 위험 지속
    Planning --> Blocked: 경로 불가
    Moving --> Slowing: 감속 위험
    Moving --> Stopped: 정지 위험
    Slowing --> Stopped: 정지 위험
    Slowing --> Moving: 위험 해소
    Stopped --> Moving: 경로 유효 / 위험 해소
    Stopped --> Replanning: 지속적 차단
    Replanning --> Moving: 대체 경로 안전
    Replanning --> Stopped: 대체 경로도 위험
    Replanning --> Blocked: 경로 실패
    Blocked --> Replanning: 제한된 간격 재시도
    Moving --> Arrived: 도착
    Slowing --> Arrived: 도착
    Arrived --> Idle: 임무 종료
```

| 상태 | 동작 |
|---|---|
| Idle | 임무 없음, 정지 |
| Planning | 경로 요청 및 pending 해제 대기, 정지 |
| Moving | 정해진 최대 속도로 이동 |
| Slowing | 감속 속도로 이동, 지속 센서 확인 |
| Stopped | 안전 우선 정지, 위험 해소 또는 지속 차단 여부 평가 |
| Replanning | 정지 상태에서 경로 재요청, 결과 대기 |
| Blocked | 정지, 경로 실패 이벤트, 일정 간격 재시도(선택) |
| Arrived | 정지 및 임무 완료 이벤트 1회 발생 |

### 7.1 의사결정 우선순위

1. 임무 취소 또는 제어 불가 / NavMesh 이탈 등 오류 상태 -> 정지.
2. 현재 충돌 위험이 높거나 이미 정지 영역에 장애물이 있음 -> 즉시 정지 명령.
3. 경로 계산 중이거나 경로 invalid/partial -> 정지하며 결과 처리.
4. 지속적 경로 차단 -> cooldown 확인 후 재탐색.
5. 위험 수준 Caution -> 감속.
6. 유효한 도착 조건 확인 -> 임무 종료.
7. 안전한 유효 경로 -> 정상 주행.

상태 전이는 위험 해제 안정화 시간, 재탐색 간격 등을 고려하여 지나치게 자주 진동하지 않게 한다. 새 임무/취소 시 이전 임무의 타이머 및 플래그를 초기화한다. 재탐색 후에도 센서가 확인한 예상 진행 구간 위험이 사라지기 전에는 무조건 속도를 원복하지 않는다. 단순 정지 모드에서 장애물을 영구적으로 감지해 교착되는 경우에는 새로운 안전한 진행 방향을 기준으로 재평가하며, 우회 공간이 없으면 대기한다.

### 7.2 제어 루프 의사코드

다음은 구현 흐름이며 컴파일 가능한 완성 코드가 아니다.

```text
OnMissionAssigned(destination):
    ValidateAgentAndTarget()
    ResetMissionTimers()
    Stop()
    RequestPath(destination)
    state = Planning

Every Update:
    if invalid or cancelled:
        Stop()
        return

    if no active mission:
        Stop()
        state = Idle
        return

    if sensor interval elapsed:
        observed = sensor.Scan()
        risk = localPlanner.Evaluate(observed, currentPath, velocity)

    if path pending:
        Stop()
        return

    if path newly resolved and status != Complete:
        Stop()
        state = Blocked

    if risk is Stop:
        Stop()
        state = Stopped (or Blocked during failed path recovery)
        if persistent route blockage and retry cooldown passed:
            RequestPath(destination)
            state = Replanning
        return

    if path invalid or blocked:
        Stop()
        if retry cooldown passed:
            RequestPath(destination)
            state = Replanning
        return

    if newly calculated path not yet evaluated against current observations:
        HoldUntilSafe()
        return

    if risk recently cleared and resume stability time not elapsed:
        HoldUntilSafe()
        return

    if IsArrived():
        Stop()
        CompleteMissionOnce()
        state = Arrived
        return

    if risk is Caution:
        ResumeAtSlowSpeed()
        state = Slowing
    else:
        ResumeAtNormalSpeed()
        state = Moving
```

MVP에서 MotionController는 agent.isStopped, agent.speed, agent.acceleration 등을 일관되게 사용한다. agent.ResetPath()는 임무 취소와 같이 기존 경로 삭제가 필요한 경우에만 적용하고 일시적 정지에 반복 호출하지 않는다. agent.isStopped는 시뮬레이션 상 정지 명령이며 물리적 제동이나 현실의 충돌 안전 보장을 의미하지 않는다.

### 7.3 작업자 및 장애물 정책

- 작업자가 가까운 통로를 가로지르는 경우에는 속도를 낮추고 우선 양보한다.
- 작업자 표면까지의 거리와 예상 진행 경로가 위험 조건에 해당하면 정지한다.
- 이동 장애물에 대해 AMR이 안전한 공간을 확보하면 내장 국소 회피를 허용하고, 회피가 불가하면 지속 차단 처리한다.
- 적재물이 완전 차단한 통로는 carving으로 탐색 가능 영역에서 제외한다.
- 대체 통로가 전혀 없으면 목적지에 도달할 수 없다는 이벤트를 남기고 정지한다. 강제 이동, NavMesh 외 이동 또는 오브젝트를 통과시키지 않는다.

## 8. 권장 소스 구조 및 클래스 계약

```text
Assets/AMRSimulation/
├── Scripts/
│   ├── Core/
│   │   ├── AMRController.cs
│   │   ├── AMRState.cs
│   │   └── AMRSettings.cs
│   ├── Navigation/
│   │   ├── GlobalPlanner.cs
│   │   └── LocalPlanner.cs
│   ├── Sensors/
│   │   ├── VirtualSensor.cs
│   │   └── ObstacleInfo.cs
│   ├── Control/
│   │   └── MotionController.cs
│   ├── Mission/
│   │   └── MissionManager.cs
│   └── Monitoring/
│       ├── SimulationLogger.cs
│       └── DebugVisualizer.cs
├── Configs/
├── Prefabs/
├── Scenes/
└── Tests/
    ├── EditMode/
    └── PlayMode/
```

| 클래스 | 권장 메서드 / 데이터 |
|---|---|
| AMRSettings | 이동, 센서, 위험, 타이머 설정 및 검증 |
| AMRController | AssignMission(), CancelMission(), UpdateState(), OnStateChanged |
| GlobalPlanner | RequestPath(), TryResolveTarget(), GetPathStatus(), GetCorners() |
| LocalPlanner | EvaluateRisk(), EvaluatePersistentBlockage() |
| VirtualSensor | Scan(), 검출 데이터 및 샘플 시간 |
| MotionController | SetTargetSpeed(), Stop(), Resume() |
| MissionManager | AssignMission(), CompleteMission(), FailMission() |
| SimulationLogger | RecordEvent(), RecordPose(), Export() |
| DebugVisualizer | UpdatePath(), DrawSensors(), DrawState() |

메서드 이름은 현재 프로젝트 코드 규칙에 맞게 변경 가능하다. 불필요한 추상화 대신 단일 책임과 교체 가능성을 지향한다. 순수 C# 로직(FSM 전이, 위험 판정, cooldown 계산 등)은 가능한 경우 Unity 의존부와 분리해서 단위 테스트한다.

### 8.1 외부 연계 계약(초기)

- 개발자 또는 기존 상위 제어기가 AMRController 또는 MissionManager의 목적지 지정 API를 호출할 수 있어야 한다.
- 임무 식별자, 목표 좌표, 현재 상태, 현재 위치, 속도, 장애물 수, 마지막 오류/차단 사유를 조회할 수 있도록 한다.
- 상태 전이와 임무 완료/실패 이벤트는 중복 발행을 방지한다.
- 기존 디지털 트윈의 운송 임무 또는 UI와 연결하는 경우 이를 변경할 필요 없이 연결할 수 있도록 작은 인터페이스를 사용한다.

## 9. 시각화 및 로깅 요구사항

### 9.1 시각화

- Scene View: Gizmos로 전방 센서, 감속/정지 영역, 탐지 객체를 표시한다.
- Game View: 필요할 때 LineRenderer 등으로 경로 코너를 연결한다. 현재 경로와 재탐색된 경로를 비교 가능하게 한다.
- 정상 주행/감속/정지/차단 상태를 색 또는 기존 UI 텍스트로 구분한다.
- 현재 위치 및 목적지, 남은 거리, 속도, 임무/위험 상태를 확인할 수 있게 한다.
- 디버그 시각화 On/Off 기능을 제공하고, 디버그 기능이 주행 로직을 변경하지 않게 한다.

### 9.2 기록 항목

이벤트 예: MissionAssigned, PathRequested, PathResolved, RiskChanged, StateChanged, ReplanRequested, Blocked, Arrived, Cancelled.
데이터 예: simulationTime, missionId, robotId, positionX/Y/Z, speed, state, risk, obstacleKind, replanCount, reason.

임무 단위 KPI:

- 목표 도달 여부와 소요시간
- 실제 이동 거리(위치 차분 누적)
- 감속·정지 횟수 및 누적 정지 시간
- 재탐색 요청 횟수/성공 횟수
- 충돌 또는 차체 중첩 이벤트(센서 감지만으로 충돌 횟수라고 정의하지 않음)
- 최소 장애물 거리(측정 기준 명시)

처음에는 로그 메모리 버퍼와 Unity Console을 활용하고 CSV/JSON 저장은 요구에 따라 추가한다. 매 프레임 불필요한 로그 출력이나 파일 쓰기를 피한다.

## 10. 구현 순서 및 수용 기준

| 단계 | 개발 내용 | 완료 기준 |
|---|---|---|
| P0 | 프로젝트 조사, Scene 및 패키지 파악 | 기존 코드·설정과 충돌 없는 구현 계획 |
| P1 | NavMesh 구축, AMR Prefab, 목적지 이동 | 복수 통로 Bake, 시작점-목적지 이동 성공 |
| P2 | VirtualSensor 및 객체 분류 | Play Mode 중 Worker/Obstacle 탐지, 자기 자신 제외 |
| P3 | FSM 및 MotionController | 정상·감속·정지·재개·도착 전이 검증 |
| P4 | 동적 장애물, Carving, 재탐색 | 기존 통로 차단 후 대체 통로 이동, 제거 후 복귀 |
| P5 | 예외 처리, 시각화, 로그 | 경로 불가 정지, 중복 이벤트 방지, 모니터링 확인 |
| P6 | 기존 디지털 트윈 연계 | 기존 Scene 및 워커 동작 유지, 외부 임무 지정 가능 |
| P7(후속) | 운동학, DWA, 다중 AMR 등 | 별도 연구 요구사항에 따라 정의 |

기존 공장 에셋이 구축된 상황에서 단일 AMR MVP 개발 기간은 약 1~2주를 가정한다. 기존 코드 호환성, Scene 규모, 검증 환경에 따라 달라질 수 있다.

## 11. 테스트 계획

테스트 Scene에는 직행 통로와 대체 통로를 각각 하나 이상 확보한다. 테스트 시작 위치, 목표, 모델 크기 및 주요 설정을 기록한다.

| ID | 테스트 시나리오 | 통과 기준 |
|---|---|---|
| T01 | 빈 통로 정상 주행 | 완전 경로 확보 및 정상 도착 이벤트 1회 |
| T02 | 고정 설비 배치 | Bake 기준 설비 내부를 경로가 통과하지 않음 |
| T03 | 워커 일시 횡단 | 위험 시 감속/정지, 통과 후 안정적으로 재개 |
| T04 | 장시간 정지한 박스 | carving 반영 및 안전한 대체 통로 경로 계산 |
| T05 | 모든 대체 통로 차단 | 통과 불가 처리 및 BLOCKED/대기, 강제 이동 없음 |
| T06 | 차단 객체 제거 | 경로 갱신 후 재시도 및 도착 |
| T07 | 옆 통로 워커 | 진행 경로와 무관한 객체에 지속 정지하지 않음 |
| T08 | 목표가 NavMesh 외부 | 제한된 투영 또는 명확한 요청 실패, 벽/층 오투영 없음 |
| T09 | 임무 수행 중 취소/변경 | 이전 임무 이벤트 중복 없음, 안전하게 정지/새 경로 요청 |
| T10 | Spawn 위치가 NavMesh 밖 | 오류 처리 및 정지, 반복 예외 없음 |
| T11 | 정지 영역 시작 시 Collider 중첩 | Overlap 검사로 탐지 및 정지 |
| T12 | 좁은 통로 및 코너 | 차체 외곽 및 여유 확보 여부 검증 |
| T13 | 재탐색 및 센서 성능 | 쿼리 빈도 제한, 매 프레임 불필요 경로 재요청 없음 |
| T14 | 다른 AMR 오브젝트 존재(선택) | 자기 자신 제외, 다른 AMR 위험 탐지 |
| T15 | 목적지 이미 가까움 | 유효한 목표 근접 조건 충족 시 정확히 완료 |
| T16 | 장애물이 감속 영역 경계에서 진동 | 상태 과도한 반복 전이 없이 안정적으로 대응 |
| T17 | 경로 재탐색 중 새 장애물 등장 | 안전 확인 없이 재출발하지 않음 |
| T18 | 기존 디지털 워커 동작 | 기존 이동, 애니메이션, 이벤트 기능 훼손 없음 |

추가 성능 지표는 초기 실측으로 결정한다. 목표 샘플링 20Hz, 재탐색 요청 간격 0.5~1초는 시작값이며 Unity Profiler에서 기존 Scene 및 로봇 수에 따른 CPU/GC, 센서 주기, 경로 갱신 지연, 프레임 시간 등을 확인한다. 실제 프레임률이 불충분하면 20Hz 샘플링 보장을 가정하지 않는다.

## 12. 후속 연구 방향

| 개선 | 목적 |
|---|---|
| DWA(Dynamic Window Approach) | 속도/가속도/회전 제약을 고려한 국소 이동 후보 평가 |
| Costmap | 장애물 거리 및 사람 주변 영역의 이동 비용을 차등 적용 |
| D* Lite | 변화하는 그래프/격자 환경의 증분 경로 탐색 |
| ORCA | 복수 이동 객체의 상호 회피 검토 |
| MAPF | 다중 AMR 경로 충돌 및 교착 방지 |
| Unity Splines | 지정 경로 및 정밀 도킹 |
| ROS 2 연동 | 실제 로봇 관제·자율주행 스택과 별도 연계 검토 |
| ML-Agents | 선택적 강화학습 기반 주행 정책 연구 |

후속 단계에서 별도 MotionController가 위치를 업데이트한다면 NavMeshAgent의 직접 Transform 갱신을 분리하고, 경로 및 Agent 내부 위치 동기화, 물리 충돌, 회전 반경, 제동을 함께 설계한다. 기존 MVP 주행 제어와 동시에 이동하지 않도록 한다.

## 13. 참고 문서

아래 Unity 공식 문서를 기준으로 설치된 버전에 맞추어 실제 API를 확인한다.

- NavMeshAgent.SetDestination: https://docs.unity3d.com/6000.0/Documentation/ScriptReference/AI.NavMeshAgent.SetDestination.html
- NavMeshObstacle: https://docs.unity3d.com/6000.0/Documentation/ScriptReference/AI.NavMeshObstacle.html
- NavMeshObstacle.carvingTimeToStationary: https://docs.unity3d.com/6000.0/Documentation/ScriptReference/AI.NavMeshObstacle.carvingTimeToStationary.html

## 14. VS Code Codex 초기 실행 프롬프트

이 문서를 Unity 프로젝트 루트 또는 docs/ 폴더에 배치하고 Codex에게 다음과 같이 지시할 수 있다.

> AMR_Simulation_SPEC.md를 전체 읽고 이 프로젝트에서 개발하려는 AMR 자율주행 시뮬레이션의 목적과 요구사항을 이해해 줘. 먼저 현재 Unity 버전, AI Navigation 패키지, Assets 내 이동 관련 스크립트, AMR 및 Digital Worker 구조, 사용 중인 Scene과 Tag/Layer 설정을 조사해. 기존 디지털 트윈 기능을 보존하고, 이미 구현된 기능은 최대한 재사용해. 명세서의 MVP를 기준으로 기존 구현 현황과 차이점, 예상 수정 파일, Unity Editor 설정, 단계별 구현 및 테스트 계획을 제시해 줘. 현재 프로젝트에서 확인하지 못한 부분은 추정하지 말고 명확히 표시해. 계획을 제시한 뒤 내가 요청한 단계부터 점진적으로 구현해 줘.

---

**명세 상태:** 설계 초안. 본 문서는 개발 목표와 초기 구현 기준을 정의하며, 아직 특정 Unity 프로젝트의 실제 Scene, 모델, 패키지, 컴파일 및 Play Mode 결과를 검증하지 않았다.
