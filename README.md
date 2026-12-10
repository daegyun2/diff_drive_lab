# `diff_drive_lab` — U자형 자율주행 모바일 매니퓰레이터(AMMR) 시뮬레이션 플랫폼

> **한 줄 요약 (TL;DR)**
> **Ubuntu 22.04 / ROS 2 Humble / Gazebo Classic 11** 환경에서 **경로 계획(Path Planning) 알고리즘 연구**와 **공장 물류 픽앤플레이스(Pick-and-Place) 자동화 실험**을 동시에 수행할 수 있도록 바닥부터 모듈형으로 구축한 **U자형 차동구동 AMMR(UR5e 6축 로봇팔 + 평행 그리퍼 + 듀얼 2D LiDAR + Nav2 + MoveIt 2)** 풀스택 시뮬레이션 패키지입니다.

---

## 1. 프로젝트 개요 (두괄식 핵심 요약)

이 저장소는 단일 ROS 2 패키지(`diff_drive_lab`) 안에 **두 가지 목적의 연구 환경**을 깔끔하게 공존시킨 프로젝트입니다.

1. **자율주행 공장 물류 AMMR 풀스택 시뮬레이션 (Gazebo Classic 11)**
   * `/logistics/order` 토픽으로 주문(예: `Rack_A`, `Rack_B`)을 받으면 로봇이 **목표 보관 랙 앞 도킹 지점까지 자율주행(Nav2)** 한 뒤, 후방 타워의 **UR5e 6축 로봇팔(MoveIt 2)** 로 선반 위 박스를 집어 로봇 중앙 저상 적재함(`cargo_deck`)에 싣고, **하역장(`Drop_Station`)으로 이동해 내려놓는 전 과정**을 완전 자동으로 수행합니다.
   * **경로 계획 연구 친화 설계:** 런치 인자 한 줄(`planner:=...`, `controller:=...`)만으로 글로벌 플래너(`SmacPlanner2D`, `NavFn`, `Theta*`, `SmacHybrid`)와 로컬 컨트롤러(`RPP`, `DWB`, `MPPI`)를 즉시 교체·비교할 수 있으며, `use_arm:=false` 옵션으로 팔을 끄고 가벼운 2D 주행 실험만 빠르게 돌릴 수도 있습니다.
2. **단독 순수 C++ 차동구동 기구학 라이브러리 (실기/단위 테스트용 원본 보존)**
   * Gazebo 없이도 차동구동 기구학(`DiffDriveKinematics`), 속도 제한(`1.2 m/s`), `0.5s` Watchdog 안전 정지를 단독 검증할 수 있는 순수 C++ 라이브러리(`diff_drive_kinematics`)와 제어 노드(`diff_drive_node`)가 훼손 없이 그대로 보존되어 있습니다.

### 한눈에 보는 핵심 스펙 & 검증 지표

| 항목 | 사양 / 검증 결과 |
|---|---|
| **실행 환경** | Ubuntu 22.04.5 LTS · ROS 2 Humble · **Gazebo Classic 11** (`gazebo_ros_pkgs`, `gazebo_ros2_control`) |
| **로봇 플랫폼** | U자형 AMMR (`0.736m × 0.477m`, `42 kg`, 저중심 `CoM Z=0.28m`) + UR5e 6축 팔 + 평행 그리퍼 |
| **주행 성능 제한** | 최대 선속도 `1.2 m/s` (`0.8 m/s²`), 최대 각속도 `2.0 rad/s` (`1.5 rad/s²`), Watchdog `0.5s` |
| **인지 센서** | 대각선 듀얼 2D LiDAR (`270° × 2` → C++ 병합 `360° /scan`, Self-hit 제거) + `50 Hz` IMU + 옵션 3D LiDAR |
| **자율주행 스택** | `slam_toolbox` (온라인 SLAM) + `Nav2` (4종 글로벌 플래너 × 3종 로컬 컨트롤러 교체 지원) |
| **매니퓰레이션** | `MoveIt 2` (KDL IK + OMPL RRTConnect + 동적 선반 충돌 회피) + **1000 Hz 6-DOF 강체 부착 플러그인** |
| **통합 시나리오 검증** | `Rack_A → cargo_deck → Drop_Station` 전 구간 `101.7s` 완주 · 차체 기울기 `pitch -0.01° / roll 0.00°` |

---

## 2. 전체 시스템 아키텍처 (그래프)

### 2.1 ROS 2 노드 · 토픽 · 액션 전체 데이터 흐름

아래 다이어그램은 **시뮬레이터(물리) → 센서 처리 → 자율주행(Nav2) & 로봇팔(MoveIt 2) → 상위 물류 매니저**까지 전체 데이터가 어떻게 연결되는지 보여줍니다.

```mermaid
flowchart TB
    subgraph SIM["Gazebo Classic 11 (factory_rack.world, /clock)"]
        GZ_PHYS["ODE Physics & Robot Model\n(u_shaped_ammr + UR5e + Gripper)"]
        GZ_CTRL["gazebo_ros2_control\n- diff_drive_base_controller\n- arm_controller (velocity PID)\n- gripper_controller (velocity PID)\n- joint_state_broadcaster"]
        GZ_STATE["libgazebo_ros_state.so\n(/gazebo/get_entity_state)"]
        GZ_ATT["ammr_cargo_attacher_plugin\n(1000 Hz 6-DOF Rigid Attach)"]
    end

    subgraph PERC["센서 병합 & 상태 발행"]
        RSP["robot_state_publisher\n(URDF -> /tf, /tf_static)"]
        MERGER["dual_lidar_merger_node (C++)\nSelf-hit 제거 + 360도 병합"]
    end

    subgraph NAV["자율주행 스택 (SLAM / Nav2)"]
        SLAM["slam_toolbox\n(지도 작성 모드)"]
        AMCL["Nav2 AMCL + Map Server\n(factory_map.yaml)"]
        NAV2["Nav2 Core (Composable)\nPlanner: Smac2D / NavFn / Theta* / SmacHybrid\nController: RPP / DWB / MPPI"]
    end

    subgraph MANIP["매니퓰레이션 스택 (MoveIt 2)"]
        MOVEIT["move_group (MoveIt 2)\nKDL IK + OMPL RRTConnect\n+ Dynamic PlanningScene"]
    end

    subgraph APP["상위 물류 오케스트레이션"]
        USER["사용자 / 상위 시스템\n/logistics/order"]
        MGR["logistics_task_manager_node (C++)\nFSM: Pickup -> Load -> Drop -> Unload"]
    end

    GZ_PHYS -- "/scan_front, /scan_rear" --> MERGER
    GZ_PHYS -- "/imu/data" --> NAV2
    GZ_CTRL -- "/joint_states" --> RSP
    GZ_CTRL -- "/odom + TF(odom->base_footprint)" --> NAV2
    RSP -- "/tf, /tf_static" --> MERGER
    RSP -- "/tf, /tf_static" --> NAV2
    RSP -- "/tf, /tf_static" --> MOVEIT

    MERGER -- "360도 /scan (base_link)" --> SLAM
    MERGER -- "360도 /scan (base_link)" --> AMCL
    MERGER -- "360도 /scan (Costmap)" --> NAV2

    AMCL -- "TF(map->odom)" --> NAV2
    NAV2 -- "/cmd_vel" --> GZ_CTRL

    MOVEIT -- "FollowJointTrajectory" --> GZ_CTRL
    GZ_CTRL -- "/joint_states" --> MOVEIT

    USER -- "Rack_A / Rack_B / HOME" --> MGR
    MGR -- "Action: /navigate_to_pose" --> NAV2
    MGR -- "Service: /compute_ik\nAction: /move_action\nTopic: /collision_object" --> MOVEIT
    MGR -- "Service: /gazebo/get_entity_state" --> GZ_STATE
    MGR -- "Topic: /ammr/cargo_attach\n(ATTACH / DETACH)" --> GZ_ATT
    MGR -- "/logistics/status" --> USER
```

### 2.2 자율 물류 픽앤플레이스 실행 시퀀스

주문 한 건(`Rack_A`)이 들어왔을 때 각 모듈이 어떤 순서로 협업하는지 나타냅니다.

```mermaid
sequenceDiagram
    actor User as 사용자 (/logistics/order)
    participant Mgr as logistics_task_manager
    participant Nav as Nav2 (Autonomous Drive)
    participant Mov as MoveIt 2 (UR5e + Gripper)
    participant Att as Gazebo Attacher (1000 Hz)

    User->>Mgr: "Rack_A" 주문 발행
    Mgr->>Nav: NavigateToPose(-2.50, +2.40, -90도)
    Note over Nav: 후방 타워(UR5e)가 Rack_A를 향하도록 도킹
    Nav-->>Mgr: 도킹 완료 (SUCCEEDED)

    Mgr->>Mov: PlanningScene에 Rack_A 1층·2층 선반 충돌체 등록
    Mgr->>Mov: gripper_open -> ready_rack -> rack_pre_grasp -> rack_grasp -> gripper_close
    Mgr->>Att: ATTACH(target_box_1 -> ur_wrist_3_link)
    Note over Att: 1000 Hz 6-DOF 강체 결합 (떨림 0%, 회전 100% 연동)
    Mgr->>Mov: rack_lift -> ready_rack_carry -> ready_deck_carry -> deck_pre_place -> deck_place
    Mgr->>Att: DETACH(target_box_1) + gripper_open
    Note over Att: 중력 복원으로 cargo_deck에 자연 안착
    Mgr->>Att: ATTACH(target_box_1 -> base_footprint)
    Mgr->>Mov: deck_retreat -> home_stow (선반 충돌체 제거)

    Mgr->>Nav: NavigateToPose(+3.00, -2.30, +90도)
    Note over Nav: 후방 타워가 Drop_Station을 향하도록 도킹
    Nav-->>Mgr: 도킹 완료 (SUCCEEDED)

    Mgr->>Att: DETACH(target_box_1)
    Mgr->>Mov: Drop_Station 테이블 충돌체 등록 + deck_grasp -> gripper_close
    Mgr->>Att: ATTACH(target_box_1 -> ur_wrist_3_link)
    Mgr->>Mov: deck_lift -> ready_drop_swing -> drop_pre_place -> drop_place
    Mgr->>Att: DETACH(target_box_1) + gripper_open
    Note over Att: Drop_Station 상판(+2.75, -3.22, +0.68)에 자연 착지
    Mgr->>Mov: drop_retreat -> home_stow
    Mgr-->>User: /logistics/status = "ORDER_COMPLETED"
```

### 2.3 로봇 TF2 좌표계 트리 (초급자를 위한 좌표 구조 이해)

ROS 2에서 **TF2**는 "지금 바퀴·라이다·로봇팔 끝이 공장 지도 기준 어디에 있는지"를 실시간으로 계산해 주는 3차원 좌표 트리입니다.

```mermaid
flowchart LR
    MAP["map\n(공장 고정 원점)"] -->|"AMCL / SLAM"| ODOM["odom\n(주행 오도메트리 원점)"]
    ODOM -->|"diff_drive_base_controller"| BFP["base_footprint\n(차체 바닥 중심 Z=0)"]
    BFP --> BL["base_link\n(차체 기준 프레임, 360도 /scan 기준)"]
    BL --> WL["left/right_wheel_link\n(구동 바퀴, y=+-0.16m)"]
    BL --> CAS["4x caster links\n(무마찰 보조구)"]
    BL --> L2F["lidar_2d_front_left\n(+0.335, +0.205, 0.132)"]
    BL --> L2R["lidar_2d_rear_right\n(-0.335, -0.205, 0.132)"]
    BL --> L3D["lidar_3d_link\n(+0.275, 0.0, 1.250)"]
    BL --> DECK["cargo_deck_link\n(중앙 적재함 Z=0.335)"]
    BL --> ARM_M["arm_mount_link\n(-0.275, 0.0, 0.9825)"]
    ARM_M --> UR["ur_base_link -> ... -> ur_wrist_3_link -> ur_tool0\n(UR5e 6축 기구학 체인)"]
    UR --> GRP["gripper_base_link -> left/right_finger_link"]
    UR --> TCP["gripper_tcp_link\n(ur_tool0 +0.11m Z, IK 목표 끝단)"]
```

---

## 3. 초급자를 위한 ROS 2 핵심 개념 지도

ROS 2가 처음이라면, 이 패키지의 6개 핵심 블록을 **사람의 몸**에 비유해 이해하면 전체 구조가 바로 잡힙니다.

| 구성 요소 | 이 프로젝트의 담당 모듈 | 직관적 비유 |
|---|---|---|
| **물리 세계 & 로봇 몸체** | Gazebo Classic 11 + `urdf/xacro/` | 로봇이 실제로 서 있는 공장 바닥, 선반, 중력, 마찰 |
| **근육 & 관절 드라이버** | `gazebo_ros2_control` + `ammr_controllers.yaml` | 바퀴 속도 명령(`/cmd_vel`)과 팔 궤적 명령을 실제 모터 움직임으로 변환 |
| **눈 & 감각 기관** | 듀얼 2D LiDAR + IMU + `dual_lidar_merger_node` | 앞·뒤에 매립된 두 라이다 시야를 합쳐 로봇 주변 360° 장애물 지도 생성 |
| **지도 제작 & 길찾기 뇌** | `slam_toolbox` + `Nav2` | 공장 지도를 그리고, 현재 위치를 찾은 뒤 장애물을 피해 목표까지 주행 |
| **팔 동작 계획 뇌** | `MoveIt 2` (`move_group`) | 선반·로봇 본체에 부딪히지 않으면서 6개 관절 각도(IK/OMPL)를 계산 |
| **작업 총괄 매니저** | `logistics_task_manager_node` | "어디 가서 뭘 집고 어디다 놓아라"를 순서대로 지휘하는 현장 반장 |

---

## 4. 디렉터리 구조 및 모듈별 상세 설명

```text
diff_drive_lab/
├── CMakeLists.txt                       # 빌드 규칙 (단독 C++ + 시뮬 노드 + Gazebo 플러그인)
├── package.xml                          # ROS 2 의존성 및 Gazebo 플러그인 export
├── include/diff_drive_lab/
│   └── diff_drive_kinematics.hpp        # [보존] 순수 C++ 차동구동 기구학 헤더
├── src/
│   ├── diff_drive_kinematics.cpp        # [보존] 순수 C++ 정·역기구학 구현
│   ├── diff_drive_node.cpp              # [보존] 단독 주행 제어 노드 (1.2 m/s, 0.5s Watchdog)
│   ├── dual_lidar_merger_node.cpp       # 대각선 듀얼 2D LiDAR -> 360° /scan 병합 노드
│   ├── logistics_task_manager_node.cpp  # 자율주행 + MoveIt 2 픽앤플레이스 총괄 FSM 노드
│   └── ammr_cargo_attacher_plugin.cpp   # Gazebo Classic 11 1000 Hz 6-DOF 강체 부착 플러그인
├── urdf/
│   ├── diff_drive_robot.urdf            # [보존] 단독 기구학 테스트용 URDF
│   └── xacro/
│       ├── ammr.urdf.xacro              # AMMR 최상위 조립 Xacro (use_arm, use_3d_lidar 인자)
│       ├── ammr_base.xacro              # U자형 차체, 구동 바퀴, 무마찰 캐스터, 센서 마운트
│       ├── ammr_arm.xacro               # UR5e(ur_description) + 평행 그리퍼 + ros2_control 조인트
│       ├── gazebo_plugins.xacro         # Gazebo Classic 11 LiDAR/IMU/ros2_control 플러그인
│       └── inertial_macros.xacro        # 박스·실린더·구 관성 텐서 계산 매크로
├── config/
│   ├── diff_drive_params.yaml           # [보존] 단독 C++ 노드 파라미터
│   ├── ammr_controllers.yaml            # ros2_control (diff_drive + arm + gripper velocity PID)
│   ├── ur5e_sim_physical.yaml           # 모바일 베이스 전복 방지용 경량화 UR5e 시뮬레이션 물성
│   ├── dual_lidar_merger.yaml           # 360° 라이다 병합 파라미터 (720 beams, Self-hit box)
│   ├── slam_toolbox_params.yaml         # 온라인 비동기 SLAM 파라미터
│   ├── nav2_params.yaml                 # Nav2 기본 설정 (SmacPlanner2D + RPP + 풋프린트)
│   ├── nav2_overrides/                  # 런치 인자 교체용 Nav2 플래너/컨트롤러 오버라이드
│   │   ├── planner_navfn.yaml           #   NavFn (Dijkstra / A*)
│   │   ├── planner_theta_star.yaml      #   Theta* (Any-angle 직선 경로)
│   │   ├── planner_smac_hybrid.yaml     #   Smac Hybrid-A* (비홀로노믹 곡률 반영)
│   │   ├── controller_dwb.yaml          #   DWB (Dynamic Window Approach)
│   │   └── controller_mppi.yaml         #   MPPI (모델 예측 경로 적분)
│   ├── moveit/                          # MoveIt 2 설정 (SRDF, KDL IK, OMPL, 조인트 한계, 컨트롤러)
│   └── logistics_locations.yaml         # 랙/하역장 도킹 포즈, 하역 슬롯, 적재 오프셋 설정
├── worlds/
│   └── factory_rack.world               # 12m × 10m 실내 공장 월드 (Rack_A/B, Drop_Station, 박스)
├── maps/
│   └── factory_map.{yaml,pgm}           # slam_toolbox로 생성·검증된 공장 2D 점유 격자 지도
├── rviz/
│   └── ammr_nav.rviz                    # AMMR 자율주행·라이다·코스트맵 전용 RViz2 레이아웃
└── launch/
    ├── view_robot.launch.py             # [보존] 단독 C++ 기구학 실행 런치
    ├── gazebo_ammr.launch.py            # Gazebo 공장 월드 + AMMR 스폰 + 컨트롤러 + 라이다 병합
    ├── dual_lidar_merger.launch.py      # 라이다 병합 노드 단독 실행 런치
    ├── slam.launch.py                   # slam_toolbox 지도 작성 + RViz2
    ├── navigation.launch.py             # Nav2 자율주행 (planner/controller 동적 교체 지원)
    ├── moveit.launch.py                 # MoveIt 2 move_group 플래닝 서버
    └── logistics.launch.py              # 물류 작업 매니저 실행 (moveit / logical 모드)
```

---

### 모듈 1: U자형 AMMR 하드웨어 모델 & 물리 제어 (`urdf/xacro/`, `config/ammr_controllers.yaml`)

* **U자형 차체 구조 (`ammr_base.xacro`):**
  * **외형 치수:** 길이 `0.736 m` × 폭 `0.477 m` (풋프린트 `x ∈ [-0.368, +0.368]`, `y ∈ [-0.2385, +0.2385]`)
  * **차동구동부:** 좌·우 구동 바퀴 반지름 `0.085 m`, 폭 `0.045 m`, 트랙 폭 `0.32 m` (`y = ±0.16 m`), 고마찰(`mu1=1.0, mu2=1.0`)
  * **보조 캐스터 4개:** 반지름 `0.025 m`, 위치 `(±0.27 m, ±0.16 m)` — 제자리 회전 시 끌림 및 오도메트리 왜곡을 막기 위해 **무마찰 구(`mu1=0.0, mu2=0.0`)** 로 모델링
  * **전방 타워 (`+X`, `x = +0.275 m`):** 높이 `1.215 m` (디스플레이, E-Stop, 최상단 `lidar_3d_link` `Z = 1.25 m`)
  * **중앙 저상 적재 공간 (`cargo_deck`):** `0.38 m × 0.465 m`, 상판 표면 `Z = 0.335 m`, 좌·우 이탈 방지 레일 포함
  * **후방 매니퓰레이터 타워 (`-X`, `x = -0.275 m`):** 상판 `arm_mount_link` (`xyz = "-0.275 0.0 0.9825"`)
  * **저중심 안정화:** 차체 질량 `42.0 kg`, 무게중심 `Z = 0.28 m`로 낮춰 급가속·급정거 시 피칭(Pitching) 방지
* **UR5e + 평행 그리퍼 (`ammr_arm.xacro`, `ur5e_sim_physical.yaml`):**
  * 공식 `ur_description` 매크로(`ur_macro.xacro`)를 `tf_prefix="ur_"`로 결합하고 `ur_tool0` 끝에 평행 그리퍼(`gripper_tcp_link` `+0.11 m`) 부착
  * 모든 6축 관절과 그리퍼는 `gazebo_ros2_control`의 **`velocity` 명령 인터페이스 + `JointTrajectoryController` PID + 피드포워드(`ff_velocity_scale: 1.0`)** 로 구동
* **그래픽 성능(RTF) 보호:**
  * Intel 내장 GPU 환경에서 실시간 계수(RTF) 저하를 막기 위해 상단 3D LiDAR는 `use_3d_lidar:=false`가 기본값입니다.

---

### 모듈 2: 공장 월드 & 1000 Hz 6자유도 강체 부착 플러그인 (`worlds/`, `src/ammr_cargo_attacher_plugin.cpp`)

* **공장 레이아웃 (`factory_rack.world`, 내부 `12.0 m × 10.0 m`, `X ∈ [-6, 6]`, `Y ∈ [-5, 5]`):**
  * 모든 랙과 스테이션 하단은 바닥(`Z = 0.0 m`)까지 닿는 솔리드 베이스로 설계해 `Z = 0.132 m` 높이의 2D LiDAR에 선명한 직사각형 윤곽이 잡힙니다.
  * `Rack_A` / `Rack_B` 1층 픽업 선반은 `Z = 0.65 m`, 2층 상단 선반은 UR5e 작업 여유를 확보한 `Z = 1.60 m`(개구부 `0.95 m`)로 설계했습니다.

| 오브젝트 | 월드 중심 `(x, y, z)` | 주요 치수 / 특징 | 권장 도킹 포즈 `(x, y, yaw)` |
|---|---|---|---|
| **Home (초기 스폰)** | `(0.00, 0.00, 0.00)` | 중앙 주행 통로 (폭 2.2m 이상) | `(0.00, 0.00, 0°)` |
| **`Rack_A`** | `(-2.50, +3.50, 0.00)` | 앞면 `Y=+3.10m`, 1층 `Z=0.65m` | `(-2.50, +2.40, -90°)` (후방 팔이 랙 정면) |
| **`target_box_1`** | `(-2.50, +3.28, 0.73)` | `0.16 m` 정육면체, `0.5 kg`, 주황 박스 | `Rack_A` 1층 위 |
| **`Rack_B`** | `(+2.50, +3.50, 0.00)` | 앞면 `Y=+3.10m`, 1층 `Z=0.65m` | `(+2.50, +2.40, -90°)` |
| **`target_box_2`** | `(+2.50, +3.28, 0.73)` | `0.16 m` 정육면체, `0.5 kg`, 하늘 박스 | `Rack_B` 1층 위 |
| **`Drop_Station`** | `(+3.00, -3.50, 0.00)` | 앞면 `Y=-3.00m`, 상판 `Z=0.60m` | `(+3.00, -2.30, +90°)` |
| **하역 슬롯 1 / 2** | `(+2.75 / +3.25, -3.22, 0.685)` | UR5e 쾌적 작업 반경(`~0.72 m`) | `Drop_Station` 상판 위 |

* **1000 Hz 6자유도 강체 부착 플러그인 (`ammr_cargo_attacher_plugin.cpp`):**
  * `/ammr/cargo_attach` (`std_msgs/msg/String`) 토픽으로 `ATTACH:<box>:<robot>:<link>` / `DETACH:<box>` 명령을 수신합니다.
  * 부착 시 현재 시점의 정확한 상대 6자유도 변환 $T_{\text{rel}} = T_{\text{parent}}^{-1} T_{\text{child}}$ 을 기록하고, Gazebo 물리 엔진의 매 스텝(`ConnectWorldUpdateBegin`, **1000 Hz**)마다 `child_model->SetWorldPose(parent->WorldPose() * T_rel)`을 갱신합니다.
  * 결과적으로 **중력 떨림 0%**, **그리퍼 손가락과 100% 일치하는 3차원 회전**, **해제 시 자연 중력 안착**을 구현합니다.

---

### 모듈 3: 듀얼 2D LiDAR 360° 병합 노드 (`src/dual_lidar_merger_node.cpp`)

* **배치:** 전방 좌측(`+0.335, +0.205, 0.132`, `+45°`, `/scan_front`)과 후방 우측(`-0.335, -0.205, 0.132`, `-135°`, `/scan_rear`)에 각 `270°` 화각(`540` 샘플, `15 Hz`) 라이다를 대각선 배치.
* **동작 원리:**
  1. `message_filters::ApproximateTime`으로 두 스캔을 동기화하고 TF2를 통해 모두 `base_link` 평면 좌표계로 변환합니다.
  2. 차체 영역(`0.736 m × 0.477 m` + 안전 마진 `0.02 m`) 내부에 찍히는 **자체 반사(Self-hit)** 포인트를 필터링합니다.
  3. `360° / 720 beams`(`0.5°` 해상도) 단일 `sensor_msgs/msg/LaserScan`(`/scan`, `RELIABLE` QoS)으로 병합해 SLAM과 Nav2 Costmap에 공급합니다.

---

### 모듈 4: SLAM & 알고리즘 교체형 Nav2 자율주행 연구 스택 (`config/nav2_*`, `launch/navigation.launch.py`)

연구자가 **코드 수정 없이 런치 옵션만으로** 경로 계획·추종 알고리즘을 비교할 수 있도록 `config/nav2_overrides/` 구조를 설계했습니다. `navigation.launch.py`가 실행 시 기본 `nav2_params.yaml`에 선택한 오버라이드 YAML을 자동 병합해 임시 파라미터 파일로 `nav2_bringup`에 전달합니다.

| 인자 | 선택 가능한 값 | 알고리즘 특성 & 연구 비교 포인트 |
|---|---|---|
| `planner` | **`smac2d`** *(기본)* | 2D A* 기반 격자 탐색 + Cost-aware 스무딩 (빠르고 균형 잡힌 기준선) |
| | `navfn` | 고전 Dijkstra / A* 포텐셜 필드 기반 (최단 거리 중심) |
| | `theta_star` | Any-angle 직선 경로 탐색 (격자 계단 현상 최소화) |
| | `smac_hybrid` | 비홀로노믹 최소 회전 반경(Hybrid-A*) 고려 (실차형 부드러운 곡률 경로) |
| `controller` | **`rpp`** *(기본)* | Regulated Pure Pursuit (곡률·장애물 근접 감속, 단순하고 예측 가능) |
| | `dwb` | Dynamic Window Approach (속도 공간 샘플링, 다중 Critic 가중치 튜닝) |
| | `mppi` | Model Predictive Path Integral (확률적 최적 제어, 고정밀 도킹 튜닝 포함) |

> **상급자 팁 — 내가 직접 작성한 C++ Nav2 플래너/컨트롤러 연결하기:**
> 1. `nav2_core::GlobalPlanner` 또는 `nav2_core::Controller`를 상속한 플러그인을 `pluginlib`로 등록합니다.
> 2. `config/nav2_overrides/planner_my_algo.yaml` (또는 `controller_my_algo.yaml`) 파일을 만들고 `plugin: "my_pkg::MyPlanner"`를 기입합니다.
> 3. 별도 런치 수정 없이 바로 `ros2 launch diff_drive_lab navigation.launch.py planner:=my_algo`로 기존 알고리즘들과 동일 조건에서 벤치마크할 수 있습니다.

---

### 모듈 5: MoveIt 2 6축 매니퓰레이터 플래닝 (`config/moveit/`, `launch/moveit.launch.py`)

* **플래닝 그룹:** `ur_manipulator` (`ur_base_link` → `gripper_tcp_link` 체인) + `gripper` (`gripper_left/right_finger_joint`)
* **솔버 & 플래너:** `kdl_kinematics_plugin/KDLKinematicsPlugin` + OMPL `RRTConnect` (`longest_valid_segment_fraction: 0.005`)
* **주요 정의 자세 (`ammr.srdf`):**
  * `home_stow`: 주행 중 차체 위로 콤팩트하게 접은 기본 자세
  * `ready_rack`: `Rack_A`/`Rack_B` 2층 선반(`Z=1.57 m`) 아래로 여유 있게 진입하는 중간 대기 자세 (`wrist Z ≈ 1.44 m`)
  * `ready_deck`: 전방 타워(`Z=1.215 m`) 상단과 수평 간섭을 모두 피해 `cargo_deck` 위로 이동하는 대기 자세 (`TCP Z ≈ 1.40 m`)

---

### 모듈 6: 물류 작업 매니저 (`src/logistics_task_manager_node.cpp`, `config/logistics_locations.yaml`)

* **주문 인터페이스:** `/logistics/order` (`Rack_A`, `target_box_1`, `Rack_B`, `target_box_2`, `HOME`) → FIFO 큐 순차 처리, 진행 상태는 `/logistics/status` 발행
* **2가지 픽앤플레이스 모드 (`pick_place_mode`):**
  * `moveit` *(기본)*: 실시간 박스 좌표 조회 → 동적 `CollisionObject`(1층 선반, 2층 선반, 하역 테이블) 등록 → 연속 분기 유지 IK + `±2π` 언래핑 → MoveIt 2 파지·적재·하역 + 1000 Hz 강체 부착
  * `logical`: 팔 없이 경로 계획·물류 스케줄링만 빠르게 검증할 때 사용하는 경량 적재 모드

---

### 모듈 7: 보존된 단독 순수 C++ 기구학 라이브러리 (`diff_drive_kinematics`, `diff_drive_node`)

* [diff_drive_kinematics.hpp](include/diff_drive_lab/diff_drive_kinematics.hpp), [diff_drive_kinematics.cpp](src/diff_drive_kinematics.cpp), [diff_drive_node.cpp](src/diff_drive_node.cpp)
* 외부 시뮬레이터 의존성 없이 차동구동 정/역기구학, 최대 선속도 `1.2 m/s` 클램핑, `0.5 s` 통신 두절 시 자동 정지(Watchdog), `/odom` 및 TF 발행을 독립적으로 테스트할 수 있습니다.

---

## 5. 설치 및 빌드 방법

### 필수 ROS 2 Humble 패키지 설치

```bash
sudo apt update
sudo apt install -y \
  ros-humble-xacro \
  ros-humble-robot-state-publisher \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-gazebo-ros2-control \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-ur-description \
  ros-humble-moveit \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-teleop-twist-keyboard
```

### 워크스페이스 클론 및 빌드

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/daegyun2/diff_drive_lab.git

cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select diff_drive_lab
source ~/ros2_ws/install/setup.bash
```

---

## 6. 시나리오별 실행 가이드 (Quick Start)

### 시나리오 A: 풀스택 자율 물류 AMMR (Nav2 + UR5e MoveIt 2 픽앤플레이스)

터미널 4개를 순서대로 실행합니다.

```bash
# [터미널 1] Gazebo 공장 월드 + U자형 AMMR + UR5e + 360° 라이다 병합
source ~/ros2_ws/install/setup.bash
ros2 launch diff_drive_lab gazebo_ammr.launch.py
```

```bash
# [터미널 2] Nav2 자율주행 + RViz2 (controller:=dwb / rpp / mppi 선택 가능)
source ~/ros2_ws/install/setup.bash
ros2 launch diff_drive_lab navigation.launch.py controller:=dwb
```

```bash
# [터미널 3] MoveIt 2 플래닝 서버
source ~/ros2_ws/install/setup.bash
ros2 launch diff_drive_lab moveit.launch.py
```

```bash
# [터미널 4] 물류 작업 매니저
source ~/ros2_ws/install/setup.bash
ros2 launch diff_drive_lab logistics.launch.py
```

준비가 끝나면 새 터미널에서 주문을 전송합니다.

```bash
# 1) Rack_A의 target_box_1 픽업 -> cargo_deck 적재 -> Drop_Station 하역
ros2 topic pub --once /logistics/order std_msgs/msg/String "{data: 'Rack_A'}"

# 2) Rack_B의 target_box_2 픽업 -> Drop_Station 하역
ros2 topic pub --once /logistics/order std_msgs/msg/String "{data: 'Rack_B'}"

# 3) 원점 복귀
ros2 topic pub --once /logistics/order std_msgs/msg/String "{data: 'HOME'}"

# 실시간 상태 모니터링
ros2 topic echo /logistics/status
```

---

### 시나리오 B: 경로 계획 알고리즘 비교 연구용 경량 모드 (팔 비활성화)

UR5e와 MoveIt 2를 끄고 순수 2D 자율주행 경로 계획 성능(경로 길이, 주행 시간, 도킹 오차, 곡률 추종)만 빠르게 비교할 때 사용합니다.

```bash
# [터미널 1] 팔 없는 경량 AMMR 스폰
ros2 launch diff_drive_lab gazebo_ammr.launch.py use_arm:=false

# [터미널 2] 원하는 플래너 × 컨트롤러 조합으로 실행
ros2 launch diff_drive_lab navigation.launch.py planner:=theta_star controller:=mppi
# 조합 예시:
#   planner   : smac2d | navfn | theta_star | smac_hybrid
#   controller: rpp | dwb | mppi

# [선택 터미널 3] 논리 적재 모드로 물류 시나리오 벤치마크
ros2 launch diff_drive_lab logistics.launch.py pick_place_mode:=logical
```

---

### 시나리오 C: SLAM 지도 새로 작성하기

공장 배치를 바꿨다면 `slam_toolbox`로 새 지도를 작성해 저장할 수 있습니다.

```bash
# [터미널 1] Gazebo 실행
ros2 launch diff_drive_lab gazebo_ammr.launch.py use_arm:=false

# [터미널 2] 온라인 SLAM + RViz2
ros2 launch diff_drive_lab slam.launch.py

# [터미널 3] 키보드 주행으로 공장 내부 스캔
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 지도 저장
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/diff_drive_lab/maps/factory_map
```

---

### 시나리오 D: 단독 순수 C++ 기구학 노드 실행 (Gazebo 없음)

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch diff_drive_lab view_robot.launch.py
```

---

## 7. 주요 ROS 2 인터페이스 요약 (토픽 / 액션 / 서비스)

| 구분 | 이름 | 타입 | 설명 |
|---|---|---|---|
| Topic | `/cmd_vel` | `geometry_msgs/msg/Twist` | 차체 속도 명령 (`diff_drive_base_controller` 리매핑) |
| Topic | `/odom` | `nav_msgs/msg/Odometry` | 바퀴 오도메트리 |
| Topic | `/scan_front`, `/scan_rear` | `sensor_msgs/msg/LaserScan` | 대각선 듀얼 2D LiDAR 원본 스캔 (`270°`, `15 Hz`) |
| Topic | `/scan` | `sensor_msgs/msg/LaserScan` | Self-hit 제거 후 `base_link` 기준 360° 병합 스캔 |
| Topic | `/imu/data` | `sensor_msgs/msg/Imu` | 차체 IMU (`50 Hz`) |
| Topic | `/logistics/order` | `std_msgs/msg/String` | 물류 주문 입력 (`Rack_A`, `Rack_B`, `HOME`) |
| Topic | `/logistics/status` | `std_msgs/msg/String` | 작업 상태 스트림 (`NAVIGATING_*`, `LOADING_*`, `ORDER_COMPLETED`) |
| Topic | `/ammr/cargo_attach` | `std_msgs/msg/String` | Gazebo 1000 Hz 6-DOF 부착/해제 명령 (`ATTACH:...`, `DETACH:...`) |
| Action | `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 자율주행 목표 이동 액션 |
| Action | `/move_action` | `moveit_msgs/action/MoveGroup` | MoveIt 2 UR5e/그리퍼 플래닝 및 실행 액션 |
| Service | `/compute_ik` | `moveit_msgs/srv/GetPositionIK` | MoveIt 2 KDL 역기구학 계산 서비스 |

---

## 8. 엔지니어링 설계 결정 & 트러블슈팅 노트 (중·상급자 필독)

실제 Gazebo Classic 11 + ROS 2 Humble 환경에서 모바일 매니퓰레이터를 구축하며 맞닥뜨린 핵심 물리·미들웨어 이슈와 해결 근거를 정리했습니다.

1. **왜 바퀴 달린 로봇 위의 UR5e는 `position` 대신 `velocity` 제어를 쓰는가?**
   * Gazebo Classic 11의 `gazebo_ros2_control`은 `<command_interface name="position">` 사용 시 내부적으로 `ODEJoint::SetPosition()`을 호출합니다. 바닥에 고정된 로봇팔에서는 문제없지만, 바퀴 위에 떠 있는 모바일 로봇에서는 관절 강제 위치 이동이 $1/\Delta t^2$ 크기의 충격량을 차체에 전달해 차체가 튀거나 옆으로 전복됩니다.
   * **`velocity` 인터페이스 + `JointTrajectoryController` PID(`p=12.0, d=0.1, ff_velocity_scale=1.0`)** 로 전환하고 시뮬레이션 링크 질량을 안정화(`ur5e_sim_physical.yaml`)하여 전 구간 차체 기울기 `< 0.02°`를 달성했습니다.
2. **왜 20 Hz `SetEntityState`나 ODE Fixed Joint 대신 1000 Hz `ammr_cargo_attacher_plugin`을 만들었는가?**
   * ROS 노드가 20 Hz(50ms)로 `/gazebo/set_entity_state`를 호출하면 그 50ms 사이 중력($\frac{1}{2}gt^2 \approx 1.2\text{ cm}$)으로 박스가 아래로 처졌다가 끌려 올라오며 심하게 떨립니다. 반대로 경량화된 손목 링크(`0.02 kg`)와 박스(`0.5 kg`)를 ODE 동적 Fixed Joint로 묶으면 25:1 질량비로 인해 솔버 진동 위험이 있습니다.
   * Gazebo 내부 `ConnectWorldUpdateBegin`(1000 Hz)에서 `SetKinematic(true)` + `parent_link->WorldPose() * rel_pose`를 동기 갱신함으로써 **떨림 0%, 6자유도 회전 100% 일치, 차체 반작용 0**을 동시에 확보했습니다.
3. **U자형 `cargo_deck` 측면 진입(`y = +0.11 m`) 및 IK 분기 연속성**
   * UR5e의 어깨 오프셋(`d4 = 0.133 m`) 때문에 `cargo_deck` 정중앙(`y = 0`)으로 내려오면 상완이 전방 타워와 간섭합니다. U자 개방 측면(`y = +0.11 m`)으로 진입하도록 설계하고, IK 선택 시 **현재 팔꿈치 분기(Elbow-up/down) 연속성 유지 + `±2π` 최단각 언래핑**을 적용해 급격한 360° 관절 풀림을 차단했습니다.
4. **환경·프레임워크 함정 영구 조치 내역**
   * **Ubuntu 22.04 Wayland + Intel GPU `gzclient` 크래시(`Assertion 'px != 0'`):** `gazebo_ammr.launch.py`에서 `QT_QPA_PLATFORM=xcb`, `OGRE_RESOURCE_PATH`, `/usr/share/gazebo-11` 경로를 자동 보강합니다.
   * **`sdformat9` 바퀴 마찰 유실:** 비병합 바퀴 링크 `<collision>`에 `name` 속성을 주면 `<gazebo reference>` 마찰이 누락되는 버그를 회피해 무명 태그를 유지합니다.
   * **`gazebo_ros2_control` XML 주석 파싱 오류:** `ur_macro.xacro` 내부 주석의 `: ` 문자열이 `rcl_parse_arguments`를 깨뜨리지 않도록 런치 시점에 XML 주석을 정규식으로 제거합니다.
   * **Humble FastDDS Lifecycle 타임아웃:** `navigation.launch.py`에서 `use_composition:=true`를 기본 활성화해 Nav2 노드 간 라이프사이클 RPC 누락을 방지합니다.
   * **MPPI `critics:` 대소문자 이슈:** `nav2_mppi_controller` 파라미터 키를 소문자 `critics:`로 고정했습니다.
   * **이전 실행에서 좀비 `gzserver`가 남았을 때:** 새 실행 시 `Entity [u_shaped_ammr] already exists` 에러가 나면 아래 명령으로 정리 후 다시 실행하세요.
     ```bash
     pkill -9 -f "gzserver|gzclient"
     ```
