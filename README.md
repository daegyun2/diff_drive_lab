# `diff_drive_lab`

ROS 2 Humble 및 Gazebo Classic 11 기반 **자율주행 모바일 매니퓰레이터(AMMR, Autonomous Mobile Manipulator Robot)** 시뮬레이션 및 경로 계획 연구 패키지입니다.

차동구동(Differential Drive) 모바일 베이스 위에 6축 매니퓰레이터(UR5e), 평행 그리퍼, 대각선 듀얼 2D LiDAR, IMU를 통합하여 **공장 내 자율주행·도킹·픽앤플레이스(Pick-and-Place) 물류 작업**과 **Nav2 기반 경로 계획/추종 알고리즘 비교 실험**을 단일 패키지에서 재현할 수 있도록 설계했습니다. 또한 시뮬레이터 없이 차동구동 기구학과 안전 제어 로직을 단독 검증할 수 있는 순수 C++ 라이브러리 및 제어 노드도 함께 포함되어 있습니다.

---

## 목차

1. [주요 기능 및 시스템 사양](#1-주요-기능-및-시스템-사양)
2. [전체 시스템 아키텍처](#2-전체-시스템-아키텍처)
3. [디렉터리 구조](#3-디렉터리-구조)
4. [모듈별 상세 설명](#4-모듈별-상세-설명)
5. [설치 및 빌드](#5-설치-및-빌드)
6. [실행 가이드](#6-실행-가이드)
7. [ROS 2 인터페이스 명세](#7-ros-2-인터페이스-명세)
8. [설계 근거 및 트러블슈팅](#8-설계-근거-및-트러블슈팅)

---

## 1. 주요 기능 및 시스템 사양

* **모듈형 AMMR 시뮬레이션:** 차동구동 베이스, 중앙 저상 적재 데크(`cargo_deck`), 후방 타워 탑재 UR5e 6축 로봇팔 및 평행 그리퍼를 Xacro 모듈로 구성했습니다.
* **360° 라이다 인지 파이프라인:** 차체 전방 좌측·후방 우측 코너에 배치된 듀얼 2D LiDAR(`270° × 2`)를 `base_link` 기준으로 좌표 변환·병합하고 차체 자체 반사(Self-hit)를 제거해 단일 360° `/scan` 토픽을 생성합니다.
* **알고리즘 교체형 Nav2 연구 환경:** 코드 수정 없이 런치 인자(`planner:=...`, `controller:=...`)만으로 글로벌 플래너 4종(`SmacPlanner2D`, `NavFn`, `Theta*`, `SmacHybrid`)과 로컬 컨트롤러 3종(`RPP`, `DWB`, `MPPI`)을 즉시 전환해 성능을 비교할 수 있습니다.
* **MoveIt 2 기반 자율 픽앤플레이스:** `/logistics/order` 주문 수신 시 목표 보관 랙 도킹 → 동적 선반 충돌 회피 플래닝 → 박스 파지 및 `cargo_deck` 적재 → 하역장(`Drop_Station`) 이동 및 하역까지 전 과정을 자동 수행합니다.
* **1000 Hz Gazebo 6자유도 부착 플러그인:** 시뮬레이션 물리 스텝과 동기화된 커스텀 월드 플러그인(`ammr_cargo_attacher_plugin`)을 통해 파지 중 중력 떨림 없이 그리퍼와 박스의 6자유도 회전·이동을 일치시킵니다.
* **단독 C++ 기구학 라이브러리:** Gazebo 의존성 없이 차동구동 정·역기구학, 속도 제한(`1.2 m/s`), `0.5 s` Watchdog을 검증할 수 있는 순수 C++ 타겟(`diff_drive_kinematics`, `diff_drive_node`)을 별도 유지합니다.

| 항목 | 사양 |
|---|---|
| **환경** | Ubuntu 22.04.5 LTS · ROS 2 Humble · Gazebo Classic 11 (`gazebo_ros_pkgs`, `gazebo_ros2_control`) |
| **모바일 베이스** | 차동구동 · `0.736 m × 0.477 m` · `42.0 kg` (무게중심 `Z = 0.28 m`) · 구동바퀴 반지름 `0.085 m`, 트랙 폭 `0.32 m` |
| **주행 제한** | 최대 선속도 `1.2 m/s` (`±0.8 m/s²`) · 최대 각속도 `2.0 rad/s` (`±1.5 rad/s²`) · `cmd_vel_timeout: 0.5 s` |
| **센서** | 대각선 듀얼 2D LiDAR (`270°`, `540` 샘플, `15 Hz`, `0.12~20.0 m`) · IMU (`50 Hz`) · 3D LiDAR (옵션, 기본 비활성) |
| **매니퓰레이터** | UR5e (`ur_description`) + 평행 그리퍼 · `velocity` 명령 인터페이스 + `JointTrajectoryController` PID |
| **자율주행 / 모션 플래닝** | `slam_toolbox` · `Nav2` (Composable Nodes) · `MoveIt 2` (`KDL` IK + `OMPL RRTConnect`) |
| **통합 검증 결과** | `Rack_A → cargo_deck → Drop_Station` 전 구간 `101.7 s` 완주 · 차체 기울기 `pitch -0.01° / roll 0.00°` |

---

## 2. 전체 시스템 아키텍처

### 2.1 노드 · 토픽 · 액션 데이터 흐름

시뮬레이터 계층에서 발생한 센서·상태 데이터가 인지, 자율주행(Nav2), 매니퓰레이션(MoveIt 2), 상위 물류 작업 매니저로 전달되는 전체 구조입니다.

```mermaid
flowchart TB
    subgraph SIM["Gazebo Classic 11 (factory_rack.world, /clock)"]
        GZ_PHYS["ODE Physics & Robot Model\n(Mobile Base + UR5e + Gripper)"]
        GZ_CTRL["gazebo_ros2_control\n- diff_drive_base_controller\n- arm_controller (velocity PID)\n- gripper_controller (velocity PID)\n- joint_state_broadcaster"]
        GZ_STATE["libgazebo_ros_state.so\n(/gazebo/get_entity_state)"]
        GZ_ATT["ammr_cargo_attacher_plugin\n(1000 Hz 6-DOF Rigid Attach)"]
    end

    subgraph PERC["센서 처리 및 상태 발행"]
        RSP["robot_state_publisher\n(URDF -> /tf, /tf_static)"]
        MERGER["dual_lidar_merger_node (C++)\n좌표 변환 + Self-hit 제거 + 360도 병합"]
    end

    subgraph NAV["자율주행 스택 (SLAM / Nav2)"]
        SLAM["slam_toolbox\n(온라인 지도 작성)"]
        AMCL["Nav2 AMCL + Map Server\n(factory_map.yaml)"]
        NAV2["Nav2 Core (Composable)\nPlanner: Smac2D / NavFn / Theta* / SmacHybrid\nController: RPP / DWB / MPPI"]
    end

    subgraph MANIP["매니퓰레이션 스택 (MoveIt 2)"]
        MOVEIT["move_group (MoveIt 2)\nKDL IK + OMPL RRTConnect\n+ Dynamic PlanningScene"]
    end

    subgraph APP["상위 작업 오케스트레이션"]
        USER["주문 입력\n(/logistics/order)"]
        MGR["logistics_task_manager_node (C++)\nPickup -> Load -> Transit -> Unload FSM"]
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

### 2.2 자율 물류 작업 시퀀스

`/logistics/order` 토픽으로 주문이 수신되었을 때 Nav2, MoveIt 2, Gazebo 부착 플러그인이 순차적으로 연동되는 과정입니다.

```mermaid
sequenceDiagram
    actor Client as 주문 발행 (/logistics/order)
    participant Mgr as logistics_task_manager
    participant Nav as Nav2
    participant Mov as MoveIt 2 (UR5e + Gripper)
    participant Att as Gazebo Attacher (1000 Hz)

    Client->>Mgr: "Rack_A" 주문 전송
    Mgr->>Nav: NavigateToPose(-2.50, +2.40, -90도)
    Note over Nav: 후방 타워(UR5e)가 Rack_A를 향하도록 도킹
    Nav-->>Mgr: 도킹 완료 (SUCCEEDED)

    Mgr->>Mov: PlanningScene에 Rack_A 1층·2층 선반 충돌체 등록
    Mgr->>Mov: gripper_open -> ready_rack -> rack_pre_grasp -> rack_grasp -> gripper_close
    Mgr->>Att: ATTACH(target_box_1 -> ur_wrist_3_link)
    Note over Att: 1000 Hz 물리 스텝 동기화 6-DOF 강체 결합
    Mgr->>Mov: rack_lift -> ready_rack_carry -> ready_deck_carry -> deck_pre_place -> deck_place
    Mgr->>Att: DETACH(target_box_1) + gripper_open
    Note over Att: 중력 복원으로 cargo_deck에 안착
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
    Note over Att: Drop_Station(+2.75, -3.22, +0.68)에 안착
    Mgr->>Mov: drop_retreat -> home_stow
    Mgr-->>Client: /logistics/status = "ORDER_COMPLETED"
```

### 2.3 TF2 좌표계 구조

로봇의 위치 추정, 센서 병합, 역기구학(IK) 계산의 기준이 되는 TF2 좌표계 계층입니다.

```mermaid
flowchart LR
    MAP["map\n(공장 전역 좌표계)"] -->|"AMCL / SLAM"| ODOM["odom\n(오도메트리 좌표계)"]
    ODOM -->|"diff_drive_base_controller"| BFP["base_footprint\n(차체 바닥 중심 Z=0)"]
    BFP --> BL["base_link\n(차체 기준, /scan 프레임)"]
    BL --> WL["left/right_wheel_link\n(구동 바퀴, y=+-0.16m)"]
    BL --> CAS["4x caster links\n(무마찰 캐스터)"]
    BL --> L2F["lidar_2d_front_left\n(+0.335, +0.205, 0.132)"]
    BL --> L2R["lidar_2d_rear_right\n(-0.335, -0.205, 0.132)"]
    BL --> L3D["lidar_3d_link\n(+0.275, 0.0, 1.250)"]
    BL --> DECK["cargo_deck_link\n(중앙 적재 데크 Z=0.335)"]
    BL --> ARM_M["arm_mount_link\n(-0.275, 0.0, 0.9825)"]
    ARM_M --> UR["ur_base_link -> ... -> ur_wrist_3_link -> ur_tool0\n(UR5e 6축 기구학 체인)"]
    UR --> GRP["gripper_base_link -> left/right_finger_link"]
    UR --> TCP["gripper_tcp_link\n(ur_tool0 +0.11m Z, IK 끝단)"]
```

### 2.4 ROS 2 구성 계층 요약

| 계층 | 구성 패키지 / 노드 | 역할 |
|---|---|---|
| **물리 시뮬레이션** | Gazebo Classic 11, `factory_rack.world` | 강체 역학, 접촉 마찰, 센서 레이캐스팅, 시뮬레이션 시간(`/clock`) 발행 |
| **하드웨어 추상화** | `gazebo_ros2_control`, `ros2_controllers` | `/cmd_vel` 및 관절 궤적 명령을 바퀴·로봇팔·그리퍼 구동기 입력으로 변환하고 `/joint_states`, `/odom` 발행 |
| **인지 및 좌표 관리** | `robot_state_publisher`, `dual_lidar_merger_node` | URDF 기반 TF 브로드캐스트 및 듀얼 2D LiDAR의 360° 단일 스캔(`/scan`) 병합 |
| **지도 작성 및 자율주행** | `slam_toolbox`, `Nav2` (`AMCL`, `Planner`, `Controller`) | 공장 점유 격자 지도 생성, 자기 위치 추정, 전역 경로 생성 및 장애물 회피 속도 명령 산출 |
| **모션 플래닝** | `MoveIt 2` (`move_group`) | KDL 역기구학 풀이, PlanningScene 충돌 검사, OMPL 기반 6축 관절 궤적 생성 |
| **작업 제어** | `logistics_task_manager_node`, `ammr_cargo_attacher_plugin` | 주문 큐 관리, Nav2·MoveIt 2 연계 상태 머신 실행, 파지 대상 강체 결합 제어 |

---

## 3. 디렉터리 구조

```text
diff_drive_lab/
├── CMakeLists.txt                       # 빌드 설정 (단독 C++ + 시뮬 노드 + Gazebo 플러그인)
├── package.xml                          # ROS 2 의존성 및 Gazebo 플러그인 경로 export
├── include/diff_drive_lab/
│   └── diff_drive_kinematics.hpp        # 단독 차동구동 기구학 헤더
├── src/
│   ├── diff_drive_kinematics.cpp        # 단독 차동구동 정·역기구학 구현
│   ├── diff_drive_node.cpp              # 단독 주행 제어 노드 (1.2 m/s 제한, 0.5 s Watchdog)
│   ├── dual_lidar_merger_node.cpp       # 대각선 듀얼 2D LiDAR 360° 병합 노드
│   ├── logistics_task_manager_node.cpp  # 자율주행 + MoveIt 2 픽앤플레이스 총괄 FSM 노드
│   └── ammr_cargo_attacher_plugin.cpp   # Gazebo Classic 11 1000 Hz 6-DOF 부착 월드 플러그인
├── urdf/
│   ├── diff_drive_robot.urdf            # 단독 기구학 테스트용 URDF
│   └── xacro/
│       ├── ammr.urdf.xacro              # AMMR 최상위 조립 Xacro (use_arm, use_3d_lidar 인자)
│       ├── ammr_base.xacro              # 모바일 베이스, 구동 바퀴, 무마찰 캐스터, 센서 마운트
│       ├── ammr_arm.xacro               # UR5e(ur_description) + 평행 그리퍼 + ros2_control 조인트
│       ├── gazebo_plugins.xacro         # Gazebo Classic 11 센서 및 ros2_control 플러그인 설정
│       └── inertial_macros.xacro        # 기본 형상 관성 텐서 계산 매크로
├── config/
│   ├── diff_drive_params.yaml           # 단독 C++ 제어 노드 파라미터
│   ├── ammr_controllers.yaml            # ros2_control 설정 (diff_drive, arm, gripper)
│   ├── ur5e_sim_physical.yaml           # 모바일 베이스 안정화를 반영한 UR5e 시뮬레이션 물성
│   ├── dual_lidar_merger.yaml           # 360° 라이다 병합 파라미터 (720 beams, Self-hit box)
│   ├── slam_toolbox_params.yaml         # slam_toolbox 온라인 비동기 SLAM 파라미터
│   ├── nav2_params.yaml                 # Nav2 기본 설정 (SmacPlanner2D + RPP + 풋프린트)
│   ├── nav2_overrides/                  # 런치 인자 교체용 Nav2 플래너/컨트롤러 오버라이드
│   │   ├── planner_navfn.yaml           #   NavFn (Dijkstra / A*)
│   │   ├── planner_theta_star.yaml      #   Theta* (Any-angle 경로)
│   │   ├── planner_smac_hybrid.yaml     #   Smac Hybrid-A* (최소 회전 반경 고려)
│   │   ├── controller_dwb.yaml          #   DWB (Dynamic Window Approach)
│   │   └── controller_mppi.yaml         #   MPPI (Model Predictive Path Integral)
│   ├── moveit/                          # MoveIt 2 설정 (SRDF, KDL IK, OMPL, 조인트 한계, 컨트롤러)
│   └── logistics_locations.yaml         # 랙/하역장 도킹 포즈, 하역 슬롯, 적재 오프셋
├── worlds/
│   └── factory_rack.world               # 12 m × 10 m 공장 월드 (Rack_A/B, Drop_Station, 박스)
├── maps/
│   └── factory_map.{yaml,pgm}           # slam_toolbox로 작성된 공장 2D 점유 격자 지도
├── rviz/
│   └── ammr_nav.rviz                    # 자율주행·라이다·코스트맵 시각화용 RViz2 설정
└── launch/
    ├── view_robot.launch.py             # 단독 C++ 기구학 노드 실행
    ├── gazebo_ammr.launch.py            # Gazebo 월드 + AMMR 스폰 + 컨트롤러 + 라이다 병합
    ├── dual_lidar_merger.launch.py      # 라이다 병합 노드 단독 실행
    ├── slam.launch.py                   # slam_toolbox 지도 작성 + RViz2
    ├── navigation.launch.py             # Nav2 자율주행 (플래너/컨트롤러 동적 교체 지원)
    ├── moveit.launch.py                 # MoveIt 2 move_group 서버 실행
    └── logistics.launch.py              # 물류 작업 매니저 실행 (moveit / logical 모드)
```

---

## 4. 모듈별 상세 설명

### 4.1 모바일 매니퓰레이터 모델 및 제어기 (`urdf/xacro/`, `config/ammr_controllers.yaml`)

* **차체 및 구동계 (`ammr_base.xacro`):**
  * 외형 `0.736 m × 0.477 m` (`x ∈ [-0.368, +0.368]`, `y ∈ [-0.2385, +0.2385]`), 총 질량 `42.0 kg`, 저중심 무게중심 `Z = 0.28 m`.
  * 전방 타워(`+X`, `x = +0.275 m`, 상단 `Z = 1.215 m`), 중앙 저상 적재 데크(`cargo_deck`, `0.38 m × 0.465 m`, 상판 `Z = 0.335 m`, 좌·우 이탈 방지 레일), 후방 매니퓰레이터 타워(`-X`, `x = -0.275 m`, 장착 플랜지 `arm_mount_link` `Z = 0.9825 m`)로 구성됩니다.
  * 좌·우 구동 바퀴(`r = 0.085 m`, `y = ±0.16 m`)는 고마찰(`mu1 = 1.0, mu2 = 1.0`)로, 4개의 보조 캐스터(`r = 0.025 m`, `(±0.27 m, ±0.16 m)`)는 제자리 회전 시 끌림을 방지하기 위해 무마찰 구(`mu1 = 0.0, mu2 = 0.0`)로 모델링했습니다.
* **매니퓰레이터 및 그리퍼 (`ammr_arm.xacro`, `ur5e_sim_physical.yaml`):**
  * `ur_description`의 공식 UR5e 매크로(`ur_macro.xacro`, `tf_prefix="ur_"`)를 `arm_mount_link`에 결합하고, 끝단 `ur_tool0`에 평행 그리퍼(`gripper_tcp_link`, `+0.11 m` Z)를 장착합니다.
  * `arm_controller`와 `gripper_controller`는 `JointTrajectoryController`의 `velocity` 명령 인터페이스와 PID + 피드포워드(`ff_velocity_scale: 1.0`)로 구동됩니다.
* **실시간 계수(RTF) 관리:** 내장 GPU 환경의 시뮬레이션 프레임 저하를 방지하기 위해 상단 3D LiDAR는 Xacro 인자 `use_3d_lidar:=false`로 기본 비활성화되어 있습니다.

### 4.2 공장 시뮬레이션 월드 및 강체 부착 플러그인 (`worlds/`, `src/ammr_cargo_attacher_plugin.cpp`)

`factory_rack.world`는 내부 `12.0 m × 10.0 m`(`X ∈ [-6, 6]`, `Y ∈ [-5, 5]`) 공간에 외벽, 폭 `2.2 m` 이상의 주행 통로, 다단 보관 랙(`Rack_A`, `Rack_B`), 하역장(`Drop_Station`), 도킹 구역 바닥 마커를 배치한 Gazebo Classic 11 SDF 월드입니다.

* 모든 랙과 스테이션 하부 베이스는 바닥(`Z = 0.0 m`)까지 닿도록 설계하여 `Z = 0.132 m` 높이의 2D LiDAR에 정확한 직사각형 윤곽이 검출됩니다.
* `Rack_A` / `Rack_B` 1층 선반 높이는 `Z = 0.65 m`, 2층 상단 선반은 UR5e 진입 여유(`0.95 m`)를 확보한 `Z = 1.60 m`입니다.

| 오브젝트 | 월드 좌표 `(x, y, z)` | 주요 규격 | 권장 도킹 포즈 `(x, y, yaw)` |
|---|---|---|---|
| **Home (스폰 원점)** | `(0.00, 0.00, 0.00)` | 중앙 주행 통로 | `(0.00, 0.00, 0°)` |
| **`Rack_A`** | `(-2.50, +3.50, 0.00)` | 앞면 `Y = +3.10 m`, 1층 `Z = 0.65 m` | `(-2.50, +2.40, -90°)` |
| **`target_box_1`** | `(-2.50, +3.28, 0.73)` | `0.16 m` 정육면체, `0.5 kg` | `Rack_A` 1층 선반 위 |
| **`Rack_B`** | `(+2.50, +3.50, 0.00)` | 앞면 `Y = +3.10 m`, 1층 `Z = 0.65 m` | `(+2.50, +2.40, -90°)` |
| **`target_box_2`** | `(+2.50, +3.28, 0.73)` | `0.16 m` 정육면체, `0.5 kg` | `Rack_B` 1층 선반 위 |
| **`Drop_Station`** | `(+3.00, -3.50, 0.00)` | 앞면 `Y = -3.00 m`, 상판 `Z = 0.60 m` | `(+3.00, -2.30, +90°)` |
| **하역 슬롯 1 / 2** | `(+2.75 / +3.25, -3.22, 0.685)` | UR5e 작업 반경 약 `0.72 m` | `Drop_Station` 상판 위 |

**`ammr_cargo_attacher_plugin` 동작 방식:**
* `/ammr/cargo_attach` 토픽으로 `ATTACH:<child>:<parent_model>:<parent_link>` 수신 시, 현재 시점의 상대 6자유도 변환 $T_{\text{rel}} = T_{\text{parent}}^{-1} T_{\text{child}}$ 을 저장하고 대상 모델의 중력을 일시 해제(`SetKinematic(true)`)합니다.
* Gazebo 물리 엔진의 `ConnectWorldUpdateBegin`(1000 Hz) 콜백에서 매 스텝 `parent_link->WorldPose() * T_rel`을 적용해 파지 중 중력 떨림을 제거하고 6자유도 회전을 완전히 동기화합니다.
* `DETACH:<child>` 수신 시 동역학 및 중력(`SetGravityMode(true)`)을 복원해 박스가 적재 데크나 하역장 위에 자연스럽게 안착합니다.

### 4.3 듀얼 2D LiDAR 360° 병합 노드 (`src/dual_lidar_merger_node.cpp`)

* 전방 좌측(`+0.335, +0.205, 0.132`, `+45°`, `/scan_front`)과 후방 우측(`-0.335, -0.205, 0.132`, `-135°`, `/scan_rear`) 스캔을 `message_filters::ApproximateTime`으로 동기화합니다.
* TF2를 이용해 모든 관측점을 `base_link` 평면으로 투영한 뒤, 차체 경계(`0.736 m × 0.477 m` + 마진 `0.02 m`) 내부의 자체 반사(Self-hit) 포인트를 제거합니다.
* 최종적으로 `360° / 720 beams`(`0.5°` 분해능)의 단일 `sensor_msgs/msg/LaserScan`(`/scan`, `RELIABLE` QoS)을 발행합니다.

### 4.4 SLAM 및 알고리즘 교체형 Nav2 스택 (`config/nav2_*`, `launch/navigation.launch.py`)

`navigation.launch.py`는 기본 파라미터(`config/nav2_params.yaml`)에 `config/nav2_overrides/`의 설정을 런타임 병합하여 플래너와 컨트롤러를 동적으로 교체합니다.

| 런치 인자 | 옵션 값 | 알고리즘 개요 |
|---|---|---|
| `planner` | **`smac2d`** *(기본)* | 2D A* 기반 격자 탐색 및 Cost-aware 스무딩 |
| | `navfn` | Dijkstra / A* 기반 포텐셜 필드 전역 탐색 |
| | `theta_star` | 격자 제약이 적은 Any-angle 직선 경로 탐색 |
| | `smac_hybrid` | 비홀로노믹 최소 회전 반경을 고려한 Hybrid-A* 탐색 |
| `controller` | **`rpp`** *(기본)* | Regulated Pure Pursuit (곡률·장애물 근접 속도 조절) |
| | `dwb` | Dynamic Window Approach (속도 공간 샘플링 및 다중 Critic 평가) |
| | `mppi` | Model Predictive Path Integral (확률적 최적 제어 기반 궤적 추종) |

**커스텀 Nav2 C++ 플러그인 연동 방법:**
1. `nav2_core::GlobalPlanner` 또는 `nav2_core::Controller` 인터페이스를 구현하고 `pluginlib`로 등록합니다.
2. `config/nav2_overrides/planner_<name>.yaml` 또는 `controller_<name>.yaml` 파일을 추가해 해당 `plugin` 이름을 지정합니다.
3. `ros2 launch diff_drive_lab navigation.launch.py planner:=<name>` 형식으로 기존 알고리즘들과 동일한 환경에서 바로 비교 실험을 수행할 수 있습니다.

### 4.5 MoveIt 2 매니퓰레이션 설정 (`config/moveit/`, `launch/moveit.launch.py`)

* **플래닝 그룹:** `ur_manipulator` (`ur_base_link` → `gripper_tcp_link`) 및 `gripper` (`gripper_left/right_finger_joint`)
* **솔버 구성:** `kdl_kinematics_plugin/KDLKinematicsPlugin` + `OMPL` (`RRTConnect`, `longest_valid_segment_fraction: 0.005`)
* **정의 자세 (`ammr.srdf`):** 주행 수납 자세 `home_stow`, 랙 2층 선반(`Z = 1.57 m`) 하부 진입용 `ready_rack` (`wrist Z ≈ 1.44 m`), 전방 타워 회피 및 중앙 데크 상부 대기용 `ready_deck` (`TCP Z ≈ 1.40 m`)

### 4.6 물류 작업 매니저 (`src/logistics_task_manager_node.cpp`, `config/logistics_locations.yaml`)

* `/logistics/order` 토픽으로 주문을 FIFO 큐에 적재하고 `/logistics/status`로 현재 진행 상태를 실시간 발행합니다.
* **`pick_place_mode: "moveit"` (기본):** 실시간 박스 위치 조회, MoveIt PlanningScene 동적 장애물(`docked_rack_shelf`, `docked_rack_tier2`, `docked_drop_table`) 등록·해제, 팔꿈치 분기 연속성 유지 + `±2π` 최단각 언래핑 IK 선택, 1000 Hz 강체 부착 연동을 수행합니다.
* **`pick_place_mode: "logical"`:** 매니퓰레이터 없이 자율주행 경로 계획 및 물류 시나리오만 빠르게 검증하기 위한 경량 적재 모드입니다.

### 4.7 단독 순수 C++ 차동구동 기구학 라이브러리 (`diff_drive_kinematics`, `diff_drive_node`)

* [diff_drive_kinematics.hpp](include/diff_drive_lab/diff_drive_kinematics.hpp), [diff_drive_kinematics.cpp](src/diff_drive_kinematics.cpp), [diff_drive_node.cpp](src/diff_drive_node.cpp)
* 외부 시뮬레이터 없이 차동구동 정·역기구학 변환, 최대 선속도 `1.2 m/s` 클램핑, `0.5 s` 명령 타임아웃 안전 정지(Watchdog), `/odom` 및 TF 발행을 독립적으로 검증할 수 있습니다.

---

## 5. 설치 및 빌드

### 의존 패키지 설치 (Ubuntu 22.04 / ROS 2 Humble)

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

### 클론 및 빌드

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

## 6. 실행 가이드

### 6.1 풀스택 자율 물류 시뮬레이션 (Nav2 + MoveIt 2)

각 명령을 별도의 터미널에서 순서대로 실행합니다.

```bash
# Terminal 1: Gazebo 공장 월드 + AMMR(UR5e 포함) + 360° 라이다 병합
source ~/ros2_ws/install/setup.bash
ros2 launch diff_drive_lab gazebo_ammr.launch.py
```

```bash
# Terminal 2: Nav2 자율주행 스택 + RViz2
source ~/ros2_ws/install/setup.bash
ros2 launch diff_drive_lab navigation.launch.py controller:=dwb
```

```bash
# Terminal 3: MoveIt 2 플래닝 서버
source ~/ros2_ws/install/setup.bash
ros2 launch diff_drive_lab moveit.launch.py
```

```bash
# Terminal 4: 물류 작업 매니저
source ~/ros2_ws/install/setup.bash
ros2 launch diff_drive_lab logistics.launch.py
```

초기화가 완료되면 새 터미널에서 주문 명령을 발행합니다.

```bash
# Rack_A (target_box_1) 픽업 -> cargo_deck 적재 -> Drop_Station 하역
ros2 topic pub --once /logistics/order std_msgs/msg/String "{data: 'Rack_A'}"

# Rack_B (target_box_2) 픽업 -> Drop_Station 하역
ros2 topic pub --once /logistics/order std_msgs/msg/String "{data: 'Rack_B'}"

# 원점 복귀
ros2 topic pub --once /logistics/order std_msgs/msg/String "{data: 'HOME'}"

# 작업 상태 모니터링
ros2 topic echo /logistics/status
```

### 6.2 경로 계획 알고리즘 비교 실험 (경량 2D 모드)

매니퓰레이터와 MoveIt 2를 비활성화하고 주행 경로 계획·제어 알고리즘만 빠르게 비교할 때 사용합니다.

```bash
# Terminal 1: 매니퓰레이터 비활성화 스폰
ros2 launch diff_drive_lab gazebo_ammr.launch.py use_arm:=false

# Terminal 2: 플래너 및 컨트롤러 조합 지정 실행
ros2 launch diff_drive_lab navigation.launch.py planner:=theta_star controller:=mppi
# planner   : smac2d | navfn | theta_star | smac_hybrid
# controller: rpp | dwb | mppi

# (선택) Terminal 3: 논리 적재 모드 물류 매니저
ros2 launch diff_drive_lab logistics.launch.py pick_place_mode:=logical
```

### 6.3 SLAM 지도 작성

공장 월드 구조를 수정한 경우 아래 절차로 `maps/factory_map`을 재생성할 수 있습니다.

```bash
# Terminal 1
ros2 launch diff_drive_lab gazebo_ammr.launch.py use_arm:=false

# Terminal 2
ros2 launch diff_drive_lab slam.launch.py

# Terminal 3 (키보드 주행으로 내부 탐색)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 탐색 완료 후 지도 저장
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/diff_drive_lab/maps/factory_map
```

### 6.4 단독 C++ 기구학 노드 실행 (Gazebo 미사용)

```bash
source ~/ros2_ws/install/setup.bash
ros2 launch diff_drive_lab view_robot.launch.py
```

---

## 7. ROS 2 인터페이스 명세

| 유형 | 이름 | 메시지 / 인터페이스 타입 | 설명 |
|---|---|---|---|
| Topic | `/cmd_vel` | `geometry_msgs/msg/Twist` | 모바일 베이스 속도 제어 명령 |
| Topic | `/odom` | `nav_msgs/msg/Odometry` | 차동구동 바퀴 오도메트리 |
| Topic | `/scan_front`, `/scan_rear` | `sensor_msgs/msg/LaserScan` | 듀얼 2D LiDAR 원본 스캔 (`270°`, `15 Hz`) |
| Topic | `/scan` | `sensor_msgs/msg/LaserScan` | Self-hit 제거 후 `base_link` 기준 360° 병합 스캔 |
| Topic | `/imu/data` | `sensor_msgs/msg/Imu` | 차체 6축 IMU 데이터 (`50 Hz`) |
| Topic | `/logistics/order` | `std_msgs/msg/String` | 물류 주문 입력 (`Rack_A`, `Rack_B`, `HOME`) |
| Topic | `/logistics/status` | `std_msgs/msg/String` | 작업 진행 상태 출력 |
| Topic | `/ammr/cargo_attach` | `std_msgs/msg/String` | 1000 Hz 6-DOF 부착/해제 명령 (`ATTACH:...`, `DETACH:...`) |
| Action | `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 목표 지점 자율주행 액션 |
| Action | `/move_action` | `moveit_msgs/action/MoveGroup` | MoveIt 2 매니퓰레이터/그리퍼 모션 플래닝 및 실행 |
| Service | `/compute_ik` | `moveit_msgs/srv/GetPositionIK` | KDL 기반 역기구학 계산 서비스 |

---

## 8. 설계 근거 및 트러블슈팅

### 주요 엔지니어링 설계 근거

1. **부유 베이스(Mobile Base) 위 매니퓰레이터의 `velocity` 제어 인터페이스 채택**
   * Gazebo Classic 11의 `gazebo_ros2_control`은 `<command_interface name="position">` 사용 시 `ODEJoint::SetPosition()`을 호출하여 관절 위치를 강제 치환합니다. 바닥에 고정되지 않은 모바일 베이스 위에서는 이 방식이 $1/\Delta t^2$ 수준의 충격량을 차체에 전달해 차체가 튀거나 전복됩니다.
   * 이를 해결하기 위해 모든 팔·그리퍼 관절을 `velocity` 인터페이스 + `JointTrajectoryController` PID(`p = 12.0, d = 0.1, ff_velocity_scale = 1.0`)로 구성하고 시뮬레이션 링크 물성(`ur5e_sim_physical.yaml`)을 조정하여 전 구간 차체 기울기를 `0.02°` 이내로 안정화했습니다.
2. **1000 Hz 월드 스텝 동기화 부착 플러그인(`ammr_cargo_attacher_plugin`) 구현**
   * ROS 서비스(`/gazebo/set_entity_state`)를 20 Hz로 폴링하면 50 ms 간격마다 중력($\frac{1}{2}gt^2 \approx 1.2\text{ cm}$)에 의한 수직 떨림과 자세 지연이 발생합니다. 반대로 경량 손목 링크(`0.02 kg`)와 박스(`0.5 kg`)를 ODE 동적 Fixed Joint로 연결하면 큰 질량비로 인해 제약 솔버 진동이 유발될 수 있습니다.
   * Gazebo 내부 `ConnectWorldUpdateBegin`(1000 Hz)에서 `SetKinematic(true)`와 6자유도 상대 변환을 동기 갱신하여 떨림 없는 강체 추종과 해제 시 자연 중력 안착을 동시에 확보했습니다.
3. **중앙 데크 측면 진입 및 IK 분기 연속성 유지**
   * UR5e 어깨 오프셋(`d4 = 0.133 m`)으로 인해 중앙 적재 데크 정중앙(`y = 0`) 접근 시 상완과 전방 타워가 간섭하므로 측면(`y = +0.11 m`) 진입 경로를 사용합니다.
   * 연속 웨이포인트(`pre_grasp → grasp`) 간 갑작스러운 자세 반전이나 360° 관절 풀림을 막기 위해 현재 팔꿈치 분기(Elbow-up/down) 연속성 유지 및 `±2π` 최단각 언래핑을 적용했습니다.

### 환경 및 프레임워크 트러블슈팅

* **Ubuntu 22.04 Wayland / Intel 내장 GPU에서 `gzclient` 종료(`Assertion 'px != 0'`):** `gazebo_ammr.launch.py`에서 `QT_QPA_PLATFORM=xcb`, `OGRE_RESOURCE_PATH`, `/usr/share/gazebo-11` 리소스 경로를 자동 설정하도록 반영되어 있습니다.
* **ROS 2 Humble FastDDS에서 Nav2 라이프사이클 타임아웃:** `navigation.launch.py`의 기본값을 `use_composition:=true`로 설정해 프로세스 내 통신 안정성을 확보했습니다.
* **`gazebo_ros2_control` URDF 주석 파싱 오류:** 서드파티 Xacro 주석 내 `: ` 문자열로 인한 `rcl_parse_arguments` 실패를 막기 위해 런치 시점 URDF에서 XML 주석을 제거합니다.
* **`sdformat9` 바퀴 마찰 설정 누락:** 비병합 바퀴 링크의 `<collision>` 태그에 `name` 속성을 생략하여 `<gazebo reference>` 마찰 파라미터가 정상 반영되도록 유지했습니다.
* **이전 세션의 잔존 프로세스로 인한 스폰 실패(`Entity [u_shaped_ammr] already exists`):** 아래 명령으로 잔존 Gazebo 프로세스를 정리한 뒤 재실행합니다.
  ```bash
  pkill -9 -f "gzserver|gzclient"
  ```
