# 공유 킥보드 자율 수거·충전 로봇 (ROS 2 Humble)

PRD「공유 킥보드 자율 수거·충전 로봇 (ROS 2)」를 코드로 옮긴 프로젝트다.
경북대학교 대구캠퍼스 맵에서 요청 접수 → 대기열 → 접근 → 카메라 확인 → 적재 → 상태별 목적지(일반 주차구역 슬롯 · 충전 스탠드 · 고장 분류 칸)에 정렬 → 로봇 충전까지
시뮬레이션에서 사람 개입 없이 돈다.

> ⚠️ **PRD와 다른 점 (팀 공유 필요)**
> PRD는 *Gazebo Classic + TurtleBot3 Waffle Pi* 를 가정했지만, 개발 VM(arm64, Ubuntu 22.04)에는
> Gazebo Classic·`turtlebot3_gazebo`·`gazebo_ros_pkgs` 의 arm64 바이너리가 **없다**.
> 그래서 **Gazebo Harmonic(gz sim 8) + ros_gz** 기반으로 만들고, 로봇은 SDF 모델로 직접 정의했다.
> 로봇은 Blender 로 만든 **SCOOTOVER v19 수거 로봇**이다 (차체 1.94 × 1.05 m (램프 포함), 적재 레인 2개, 뒤 램프 후진 적재, 앞 램프로 충전 거치대에 꽂기, 360° 라이다 + 앞 카메라).
> 주행은 **자동차식**이다: 회전 중심은 뒷바퀴 축, 제자리 회전 없음, 최소 회전 반경 1.8 m ([docs/PLAN_CARLIKE_DRIVING.md](docs/PLAN_CARLIKE_DRIVING.md)).
> 노드·인터페이스는 시뮬레이터와 무관하므로 x86 PC에서 Classic으로 옮겨도 그대로 쓸 수 있다.

> 📌 실행 명령만 빠르게 보려면 **[KNU_COMMANDS.md](KNU_COMMANDS.md)** (경북대 시나리오), 옵션·확인 명령은 [GAZEBO_COMMANDS.md](GAZEBO_COMMANDS.md).
> 시나리오별 상황·예상 결과·통과 기준은 [src/kickboard_sim/config/scenarios_knu/README.md](src/kickboard_sim/config/scenarios_knu/README.md).

---

## 1. 폴더 구조

```
ROS_TermProject/
├── README.md, KNU_COMMANDS.md, GAZEBO_COMMANDS.md, CONTRIBUTING.md, UPLOAD_LIST.md
├── run_all_knu.sh                 # 경북대 시나리오 전체(또는 고른 것) 실행 → 통과 요약 + 리플레이
├── docs/                          # 계획·기록 문서, 결과물(knu_results/), 문서 사이트(site/)
├── tools/                         # 벤치마크·검증 스크립트 (bench_logic.py 등)
├── patches_for_team/              # 11월 중순 담당자별 패치·변경 내역 (기록)
├── robot_blender/                 # Blender 원본 내보내기 (로봇·충전소·킥보드)
└── src/
    ├── kickboard_interfaces/      # (E) msg / srv / action
    │   ├── msg/   ScooterState, RobotStatus, QueueItem, QueueStatus, AdminAlert,
    │   │          TagDetection(Array), ScooterTruthArray(시뮬 전용)
    │   ├── srv/   RequestCollection, GetQueue, CancelRequest, SetConfig,
    │   │          EnqueueRequest·SelectNextTarget·UpdateRequestStatus (내부용)
    │   └── action/ CollectScooter, DockToCharger, GoToPose(nav_bridge 내부용), LoadScooter·UnloadScooter(arm_loader)
    ├── kickboard_robot/           # 직접 구현 노드 (rclpy)
    │   ├── kickboard_robot/
    │   │   ├── scooter_fleet_sim.py   F1  킥보드 펌웨어 흉내 (시나리오 재생, GPS 노이즈, 캠퍼스 이벤트, 거치대 센서)
    │   │   ├── request_gateway.py     F2  요청 검증·좌표 변환·순번 응답
    │   │   ├── geo.py                 F3  위경도 ↔ map(ENU) 변환 (라이브러리)
    │   │   ├── queue_manager.py       F4 F12 F13 F15  대기열·점수식·취소·SetConfig·RViz 마커
    │   │   ├── queue_logic.py             사유·가중치·점수식/기아 방지 상한·요청 병합 (ROS 무관)
    │   │   ├── mission_manager.py     F5 F11 F14  상태 머신, /robot_status, /admin_alerts (기본판)
    │   │   ├── mission_manager_campus.py  캠퍼스 맵 미션 (거치대 슬롯 하역, 캠퍼스 이벤트) — 경북대 맵에서 실제로 뜨는 판
    │   │   ├── mission_manager_station.py 킥보드 충전소가 따로 있는 맵(street_cs)용
    │   │   ├── mission_logic.py           상태·판단 규칙·적재함(Cargo)·충전 자리(ChargerSlots) (ROS 무관)
    │   │   ├── nav_bridge.py          F6  GoToPose ↔ Nav2 또는 자체 주행 (simple), 재시도
    │   │   ├── kinematic_planner.py       Hybrid A* + Reeds-Shepp 경로 계획·추종 (자동차식, ROS 무관)
    │   │   ├── reeds_shepp.py             Reeds-Shepp 곡선
    │   │   ├── campus_nav.py              큰 지도용 경로 (격자 그래프 Dijkstra + 로봇 주변 70 m 창)
    │   │   ├── planner.py · occupancy.py · surface.py   코스트맵·A*·빈 자리 / 지도 읽기 / 노면(차도·인도) 비용
    │   │   ├── motion.py                  자동차식 속도 제한(car_limit)·뒤축 변환·제어기
    │   │   ├── collector.py           F7 F8  CollectScooter: 이동 → 확인 → 정렬(후진 도킹) → 적재
    │   │   ├── collector_logic.py         적재 자리·태그 면 ID·도킹 계산 (ROS 무관)
    │   │   ├── arm_loader.py              [시뮬] SCOOTOVER 적재·하차 애니메이션 (Load/UnloadScooter action, sim:=gz)
    │   │   ├── drop_zones.py              주차구역·충전소 하역 자리 계산 (기본판, ROS 무관)
    │   │   ├── battery_manager.py     F9  가상 배터리 (거리×k1 + 시간×k2)
    │   │   ├── dock_controller.py     F10 DockToCharger: snap(기본) / precise(태그 기반 정밀 진입)
    │   │   ├── ops_monitor.py             운영 현황 → /ops_status, RViz 마커, 리플레이 기록(jsonl)
    │   │   ├── sim_lidar.py               [시뮬] 2D 라이다 흉내 -> /scan (지도 + 킥보드 정답 위치 + 장애물·보행자)
    │   │   ├── sim_localizer.py           [시뮬] 정답 위치로 map->odom 보정 (Gazebo + simple)
    │   │   ├── sim_tag_detector.py        [시뮬] 카메라+AprilTag 검출 흉내 (FOV·거리·노이즈)
    │   │   ├── status_panel.py            [시뮬] Gazebo 'Kickboard status' 패널 (/echo)
    │   │   ├── gz_utils.py · terrain.py   [시뮬] Gazebo 모델 생성·상태 색 / 지형 높이
    │   │   ├── apriltag_adapter.py        apriltag_ros 출력 → /tag_detections
    │   │   ├── fake_base.py               [시뮬] Gazebo 없는 kinematic 베이스
    │   │   ├── analyze.py                 PRD 7장 지표 계산 (rosbag)
    │   │   ├── extended_*.py              확장 프로필 노드 (extended.launch.py 전용)
    │   │   └── *_logic.py (그 밖), queue_book.py, profiling.py   가공부 제안 (docs/PIPELINE.md)
    │   └── test/                      단위 테스트 (pytest)
    └── kickboard_sim/             # (A) 시뮬레이션 환경
        ├── worlds/knu_campus.sdf, knu_campus_flat.sdf   경북대 캠퍼스 전체 (지형 / 평지)
        ├── worlds/knu_k00~k32.sdf      시나리오 전용 작은 world (map:=local)
        ├── worlds/kickboard_world.sdf, street*.sdf, campus_extended.sdf   이전 맵 (지금 시나리오는 안 씀)
        ├── models/                     kickboard_robot(SCOOTOVER v19), g30_scooter, kickspot_4, scootover_robot_station, knu_campus, charging_station
        ├── config/maps/<맵>.yaml       맵 설정 (GPS 기준점, 로봇 도크, 주차·충전 구역·슬롯, 맵별 노드 파라미터)
        ├── config/map_config.yaml      기본 맵(kickboard_world) 설정 — 맵 설정이 없을 때 쓰임
        ├── config/robot_params.yaml    노드 기본 파라미터
        ├── config/scenarios_knu/       ★ 경북대 시나리오 k00~k32 (+ README.md, catalog.html)
        ├── config/scenarios_extended/  확장 프로필 시나리오 s10~s19
        ├── config/nav2_params.yaml, gz_bridge.yaml, gz_gui.config, apriltag.yaml, scootover_rig.json, blender_assets.json
        ├── maps/                       주행 지도(png/pgm + yaml), 물리 지도(_lidar), knu_campus.json, 원본(knu_campus_src/)
        ├── scripts/                    맵·시나리오 생성기, 실행·검증·리플레이 스크립트
        ├── launch/bringup.launch.py    ★ 전체 실행 (아래 두 개를 포함)
        ├── launch/sim.launch.py        Gazebo/브리지/TF/라이다/위치 보정/(Nav2)/(RViz)
        ├── launch/system.launch.py     직접 구현 노드들
        ├── launch/map_utils.py         맵 이름 → world·지도·맵 설정 경로
        ├── launch/extended*.launch.py, nav2_extended.launch.py   확장 프로필
        ├── archive/campus_map/         예전 소형 캠퍼스 맵 (빌드·실행 대상 아님)
        └── rviz/kickboard.rviz
```

### 노드 연결 한눈에 보기

```
scooter_fleet_sim ──RequestCollection──▶ request_gateway ──EnqueueRequest──▶ queue_manager
       │ /scooter_states ───────────────────────────────────────────────────▶ (자동 취소)
       │ /sim/scooter_truth ─▶ sim_tag_detector ─/tag_detections─▶ collector, dock_controller
       │ /sim/obstacles ─▶ sim_lidar ─/scan─▶ nav_bridge, collector, mission_manager
       │ /zone_occupancy, /sim/campus_events ─▶ mission_manager(campus)
                                                                          ▲
mission_manager ──SelectNextTarget / UpdateRequestStatus──▶ queue_manager │
       ├──CollectScooter(action)──▶ collector ──GoToPose──▶ nav_bridge ──▶ Nav2 또는 /cmd_vel
       │                                └──LoadScooter──▶ arm_loader (sim:=gz)
       ├──UnloadScooter(action)──▶ arm_loader (sim:=gz, 없으면 정지 시간으로 대신)
       ├──DockToCharger(action)───▶ dock_controller ──GoToPose──┘
       └── /robot_status ◀── /battery_pct ── battery_manager ◀── /odom
모든 노드 ─/mission_events─▶ ops_monitor ─▶ /ops_status, /ops_markers, ~/.ros/kickboard_ops/*.jsonl
```

`mission_manager` 노드 이름으로 실제로 뜨는 실행 파일은 맵 설정의 `mission_variant` 로 정해진다
(`campus` → `mission_manager_campus`, `station` → `mission_manager_station`, 없으면 `mission_manager`). 경북대 맵은 모두 `campus` 다.

---

## 2. 설치 & 빌드

ROS 2 Humble, Gazebo Harmonic, ros_gz 가 설치되어 있고 `~/.bashrc` 가 source 한다고 가정한다.
Python 의존성: `python3-yaml`, `python3-numpy`, `python3-scipy` (`package.xml`). 맵·시나리오 생성 스크립트를 돌릴 때는 `opencv`(cv2) 도 필요하다.

> **이 문서의 모든 명령은 워크스페이스(clone 한 `ROS_TermProject` 폴더) 안에서 실행한다고 가정한다.**
> 폴더를 어디에 두었든 그 폴더로 이동한 뒤 명령을 실행하면 된다.

```bash
colcon build --symlink-install
```

```bash
source install/setup.bash
```

**코드를 고친 뒤에는 항상 다시 `colcon build`** 한다. 이 환경에서는 `--symlink-install` 이어도
Python 노드(`kickboard_robot`) 파일이 `install/` 로 복사되기 때문에, 재빌드하지 않으면 예전 코드가 실행된다.
(launch·YAML·SDF 는 링크되므로 바로 반영된다.)

**선택 설치** — 쓰고 싶은 모드에서만 필요:

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup
```

```bash
sudo apt install ros-humble-apriltag-ros
```

---

## 3. 실행

새 터미널마다 워크스페이스에서 `source install/setup.bash` 를 먼저 한다. 시나리오를 차례로 돌리고 결과·리플레이까지 만드는 방법은 [KNU_COMMANDS.md](KNU_COMMANDS.md).

### 3-1. 가장 기본: 시나리오 하나

```bash
ros2 launch kickboard_sim bringup.launch.py scenario:=k08 map:=local rtf:=4 start_delay:=15
```

시나리오 k08(한 장소에 상태가 다른 킥보드 7대)을 그 주변만 잘라 만든 작은 world(`knu_k08`)에서 4배속으로 돌린다.
`scenario` 를 빼면 기본값도 `k08` 이다. `map:=local` 을 빼면 시나리오 YAML 의 `map`(캠퍼스 전체 `knu_campus_flat`, k25 만 `knu_campus`)을 쓴다.
끝나도 자동으로 꺼지지 않으므로 `Ctrl+C` 로 끈다. 터미널 로그의 `[상태] A -> B` 줄로 상태 머신 진행을 볼 수 있다.

**킥보드 색 = 상태** (`scooter_fleet_sim` 이 상태가 바뀔 때마다 모델을 새 색으로 다시 만든다, `gz_utils.py`)

| 부분 | 색 | 뜻 |
|---|---|---|
| 발판 | 초록 | 정상 (슬롯에 바르게 서 있음, 배터리 정상) |
| 발판 | 빨강 | 넘어짐 (FALLEN) |
| 발판 | 검정 | 고장 (BROKEN) |
| 발판 | 주황 | 주차구역 밖 (OUT_OF_ZONE) |
| 발판 | 노랑 | 정렬 불량 (MISALIGNED: 거치대 근처지만 슬롯 밖·비뚤게) |
| 발판 | 보라 | 배터리 부족 (LOW_BATTERY, 서 있고 구역 안) |
| 기둥·핸들 | 빨강 | 고장 |
| 기둥·핸들 | 청록 | 충전 스탠드에 꽂혀 충전 중 |
| 기둥·핸들 | 보라 | 배터리 < 20% |
| 기둥·핸들 | 회색 | 그 외 |

캠퍼스 맵에서는 처리가 필요한 킥보드(발판이 초록이 아님) 위에 같은 색 신호등이 붙는다.
킥보드 모델 이름은 `scooter_<id>`, 로봇에 실린 것은 `cargo_<id>` 다. Gazebo 카메라는 기본으로 로봇을 따라간다 (`follow:=false` 로 끔).

**킥보드 상태 패널** — Gazebo 오른쪽 아래 `Kickboard status (press Echo)` 패널에서 **Echo** 를 누르면
`status_panel` 노드가 보내는 목록이 1초마다 갱신된다 (토픽 칸은 기본값 `/echo` 그대로).
캠퍼스 맵에서는 맨 위에 `ops_monitor` 가 만든 `[지금]`(하는 일 → 목적지), `[이유]`, `[적재]`(실린 킥보드 → 보낼 곳), `[결과]`(정렬 완료·대기·실패 수) 줄이 붙는다.
패널은 `config/gz_gui.config` (gz-sim8 기본 GUI + TopicEcho) 로 붙는다. 터미널에서는 `gz topic -e -t /echo`.

**수거 과정 (SCOOTOVER v19, `collector.py` · `arm_loader.py`)**
1. NAVIGATING: 킥보드 GPS 위치에서 `approach_standoff`(1.8 m) 떨어진 곳까지 주행
2. VERIFYING: 카메라로 태그 확인. 안 보이면 앞뒤 원호로 둘러본다 (`verify_timeout_sec` 10 s)
3. ALIGNING: 기본 `align_spot_mode: dock` — 적재 자리 앞 대기점(2~3.5 m)까지 간 뒤 직선 후진으로 뒤 램프를 킥보드 앞바퀴에 댄다. 어긋나면 앞으로 뺐다 다시 후진해 맞춘다 (`fine_align`, 허용 앞뒤 0.05 m · 옆 0.08 m · 3°)
4. LOADING: 뒤 램프·셔틀·팔로 레인(왼쪽부터)에 싣는다 (Gazebo, `arm_loader`). kinematic 에서는 `load_time_sec` 정지로 대신한다

**하역 장소는 킥보드마다 다르다** (실을 때 `/scooter_states` 로 결정, `mission_manager_campus.py`)

| 실은 킥보드 | 하역 |
|---|---|
| 고장 코드 있음 | **고장 분류 칸** (일반 구역 거치대의 반대 방향 칸 2개). 배터리가 부족해도 충전하지 않는다 |
| 배터리 < 20% | **충전 주차구역 충전 스탠드** — 앞 램프로 밀어 Kickspot 거치대에 꽂는다. 충전 칸이 하나도 없으면 일반 슬롯에 세우고 '충전 대기' 관리자 알림 |
| 그 외 (넘어짐·불법 주차·정렬 불량·신고) | **일반 주차구역 정상 슬롯** — 뒤 램프로 내려 세운다 |

- 칸 배정은 하역하러 갈 때 한다: 거치대 센서(`/zone_occupancy`)로 빈 칸을 보고 로봇에서 가까운 구역부터. 한 대씩 내린다.
- 하역하러 가는 때: 적재함(2칸)이 찼을 때, 대기열이 비었을 때. 로봇 배터리가 부족하면 실은 채 도크에서 충전부터 한다.
- 도크(로봇 충전소 차고)에서는 킥보드를 내리지 않는다.
- 돌발 이벤트(`/sim/campus_events`): `stand_fault`(그 칸 안 씀), `zone_closed`(구역 일시 폐쇄), `robot_fault`(로봇팔 고장 → 대상을 대기열에 되돌리고 도크에서 정비 대기, 이후 수거 중지).

**도킹** (`dock_controller`, `robot_params.yaml` 의 `dock_mode`): 기본 `snap` — 충전소 앞까지 주행 → 도킹 자리로 들어간 뒤
시뮬레이터에서 도킹 자리로 맞춤 (Gazebo `set_pose`, kinematic `fake_base` 의 `/sim/set_robot_pose`). `precise` 는 태그를 보며 P제어로 정밀 진입.
snap 모드의 도킹 오차(거의 0)는 시뮬레이터에서 맞춘 값이므로, 정밀 도킹 성능 지표로 쓰려면 `precise` 로 측정한다.

로봇 치수 (`models/kickboard_robot/model.sdf`, 원점 = 차체 중심 아래 지면 = `base_footprint`, +x 앞)

| 부분 | 값 |
|---|---|
| 차체 | x −0.98 ~ +0.96 (램프 포함), 반폭 0.525 (`motion.py`, `mission_logic.py`) |
| 뒷바퀴 축 | x −0.62 (`rear_axle` TF, 자동차식 회전 중심) |
| 라이다 | `base_scan` (0.86, 0, 1.04), 360빔. 시뮬에서는 `sim_lidar` 가 만든다 |
| 카메라 | `camera_link` (0.9125, 0, 0.38), FOV 62.2°, 검출 거리 3 m (`sim_tag_detector`) |
| 적재 레인 | 2개: 0 = 왼쪽 y +0.27, 1 = 오른쪽 y −0.27 |

### 3-2. launch 인자 (`bringup.launch.py`)

```bash
ros2 launch kickboard_sim bringup.launch.py scenario:=k01 sim:=kinematic rviz:=true
```

| 인자 | 기본값 / 값 | 설명 |
|---|---|---|
| `scenario` | **`k08`**, `k00` … `k32` 또는 YAML 절대경로 | `config/scenarios_knu/<이름>.yaml` |
| `map` | **(빈 값)** / `local` / 맵 이름 | 빈 값: 시나리오 YAML 의 `map`. `local`: 시나리오 전용 작은 world `knu_<시나리오>`. 이름: `knu_campus`, `knu_campus_flat`, `knu_k08` … |
| `sim` | **`gz`** / `kinematic` | `kinematic`: Gazebo 없이 `fake_base` 가 `/cmd_vel` 적분. 로직만 빠르게 검증 (팔 애니메이션 없음) |
| `nav` | **`simple`** / `nav2` | `simple`: 자체 주행 (`kinematic_planner` Hybrid A* + Reeds-Shepp, 큰 지도는 `campus_nav`). `nav2`: Nav2 설치 필요 |
| `perception` | **`sim`** / `apriltag` | `sim`: 실제 위치 + 카메라 FOV로 검출 흉내 (카메라 렌더링 생략). `apriltag`: 실제 카메라 영상 + apriltag_ros |
| `gui` | **`true`** / `false` | Gazebo GUI 표시 여부 (`false` 면 서버만) |
| `sensors` | **`true`** / `false` | `false`: Gazebo 센서 렌더링 플러그인을 뺀다. 디스플레이 없는 SSH 세션용 |
| `rviz` | `true` / **`false`** | RViz (`/ops_markers`·`/ops_map_markers`·`/queue_markers`, 스캔, 오도메트리) |
| `rtf` | **`1.0`** | Gazebo 배속 (예: `4` = 4배속, `0` = 최대한 빠르게). 노드는 모두 sim time 을 따른다 |
| `speed` | **(빈 값)** | 로봇 최고 속도 m/s 덮어쓰기 (`nav_bridge` `v_max`). 비우면 맵 설정 값 (경북대 1.2) |
| `follow` | **`true`** / `false` | Gazebo 카메라가 로봇을 따라감 (GUI 일 때) |
| `start_delay` | **`6.0`** | Gazebo 기동 후 노드 시작까지 대기(초). 캠퍼스 world 는 `15`, 로봇이 안 생기면 `20` |
| `arm` | **`true`** / `false` | `sim:=gz` 에서 적재·하차 애니메이션. `false` 면 정지 시간으로 대신 |

**VM 이 느리거나 뜨거울 때** (가벼운 순):
1. `sim:=kinematic rviz:=true` — Gazebo 없이 로직만. 가장 가볍다.
2. `gui:=false rviz:=true` — Gazebo 는 화면 없이 서버로만, RViz 로 본다. Gazebo GUI 가 가장 무겁다.
3. `map:=local` — 캠퍼스 전체 대신 시나리오 주변만.
4. 시뮬레이션은 한 번에 하나만. 다른 앱(브라우저, VS Code)은 닫는다.

> 성능 메모: rclpy `MultiThreadedExecutor` 를 쓰지 않는다 — 메시지마다 오버헤드가 커서 노드당 20~60% 를 썼다.
> 모든 노드는 단일 스레드 executor(`common.spin_single`)로 돌고, 오래 걸리는 Action 작업만 `common.run_blocking()` 으로 작업 스레드에서 실행한다.
> 새 노드를 만들 때도 이 방식을 따른다. `perception:=sim` 이면 로봇 카메라 센서를 SDF 에서 빼서 렌더링 부하를 없앤다.

> SSH 등 디스플레이가 없는 터미널에서 Gazebo를 띄우면 ogre 가 `Couldn't open X display` 로 죽는다.
> 데스크톱 터미널에서 실행하거나, `gui:=false sensors:=false` 를 쓰거나, `sim:=kinematic` 을 쓴다.

### 3-3. 시나리오 (경북대 캠퍼스, `config/scenarios_knu/`)

33개(k00~k32): A 상태별 기본(k01~k08) · B 복합 판단(k09~k12) · C 수용량·적재량(k13~k19) · D 운영 중 돌발상황(k20~k32) · E 운영 환경(k00).
목록과 실행 명령은 [KNU_COMMANDS.md](KNU_COMMANDS.md) 7번, 킥보드별 예상 처리·통과 기준은 [scenarios_knu/README.md](src/kickboard_sim/config/scenarios_knu/README.md),
지도로 보려면 같은 폴더의 `catalog.html`.

시나리오 YAML 은 `scripts/build_knu_scenarios.py` 가 만든다 (좌표를 직접 고치지 말고 스크립트의 장소 정의를 고친다). 형식:

```yaml
name: "K08. ..."
map: knu_campus_flat
robot: {initial_battery_pct: 100, capacity: 2}
expected:            # 킥보드별 예상 처리 (check_knu_runs.py 가 비교)
  - {id: 3, order: 1, dest: general, zone: P18, reasons: ["넘어짐", "불법 주차"]}
scooters:            # id = 킥보드 태그 id (시뮬 검출). model: false 면 요청만 오고 실물 없음, spawn_at: 등장 시각(s)
  - {id: 3, x: 378.28, y: -122.47, yaw_deg: 147.4, tilt_deg: 90, battery_pct: 62}
  # 캠퍼스 필드: fault, slot, charging, silent, false_report
events:              # fall | stand | battery | move | rent | return | obstacle | remove_obstacle | pedestrian
  - {t: 10, id: 3, type: fall}   # 캠퍼스: report | fault | park | gps_drift | stand_fault | zone_closed | robot_fault, after_drop: N
params: {}           # (선택) 노드 파라미터 덮어쓰기: params.<노드>.<파라미터>
```

요청 조건(펌웨어 판정, `scooter_fleet_sim`): 기울기 > 45° → `FALLEN`, 고장 코드 → `BROKEN`, 주차구역(슬롯) 밖 → `OUT_OF_ZONE`, 거치대 6 m 안이지만 슬롯 밖 → `MISALIGNED`, 배터리 < 20% → `LOW_BATTERY`.
캠퍼스 맵에서 '구역 안' = 거치대 슬롯에 바르게 서 있음 (슬롯 중심 0.4 m, 방향 30° 안). 사용자 신고는 `report` 이벤트로 `OBSTRUCTION`·`REPORTED` 등.
정확히 45°·20% 는 정상으로 본다. 자동 취소(F13)는 반대 조건을 모두 만족하고 고장이 없을 때.

파라미터 우선순위: `robot_params.yaml` < 맵 설정의 `params.<노드>` < 시나리오 YAML 의 `params.<노드>` < launch 가 정한 값 (`system.launch.py`).

---

## 4. 실행 중 확인·조작

```bash
ros2 topic echo /ops_status        # 지금 하는 일 · 어디로 · 왜 · 목적지 · 정렬 결과 (JSON)
```

```bash
ros2 topic echo /robot_status      # 로봇 상태 · 배터리 · 적재 수
```

```bash
ros2 topic echo /queue_status      # 대기열과 점수
```

```bash
ros2 topic echo /mission_events    # 모든 노드의 이벤트 JSON
```

```bash
ros2 topic echo /zone_occupancy    # 거치대 슬롯에 서 있는 킥보드
```

```bash
ros2 topic echo /admin_alerts      # 관리자 알림 (충전 대기, 스탠드 고장, 수거 불가 …)
```

```bash
ros2 action send_goal /dock_to_charger kickboard_interfaces/action/DockToCharger "{station_id: station_1}" --feedback
```

P1 서비스:

```bash
ros2 service call /get_queue kickboard_interfaces/srv/GetQueue
```

```bash
ros2 service call /cancel_request kickboard_interfaces/srv/CancelRequest "{scooter_id: '2'}"
```

```bash
ros2 service call /set_config kickboard_interfaces/srv/SetConfig "{return_battery_pct: 30.0, capacity: 2, w_r: -1.0, w_t: 2.0, w_d: -1.0}"
```

(음수 = 변경 안 함.) 수동으로 수거 요청 넣기 — 위경도는 맵 설정의 `gps_origin`(경북대 35.8904, 128.6103) 근처, 거리 제한 `max_range_m`(경북대 1200 m):

```bash
ros2 service call /request_collection kickboard_interfaces/srv/RequestCollection "{scooter_id: '99', lat: 35.8906, lon: 128.6105, reason: 1}"
```

사유 코드(`RequestCollection.srv`): 1 FALLEN, 2 OUT_OF_ZONE, 3 LOW_BATTERY, 4 BROKEN, 5 OBSTRUCTION, 6 REPORTED, 7 MISALIGNED.
(실물이 없는 ID라 확인 실패 경로를 탄다. 실물이 있는 킥보드는 시나리오 YAML 로 추가한다.)

---

## 5. 결과 확인과 지표

**시나리오 통과 판정 · 리플레이** (경북대 시나리오): `ops_monitor` 가 실행마다 `~/.ros/kickboard_ops/<시나리오>_<시각>.jsonl` 을 남긴다.
`run_all_knu.sh` 를 쓰면 끝날 때 자동으로 만든다. 하나씩 돌렸을 때:

```bash
python3 src/kickboard_sim/scripts/check_knu_runs.py      # 시나리오 YAML 의 expected 와 비교해 통과/부분
```

```bash
python3 src/kickboard_sim/scripts/build_ops_replay.py    # 리플레이 -> results/ops_replay.html
```

**PRD 7장 지표** (`analyze`, rosbag 의 `/mission_events`):

```bash
ros2 bag record -o bags/k08 /mission_events /robot_status /queue_status
```

시나리오가 끝나면 Ctrl+C 후:

```bash
ros2 run kickboard_robot analyze bags/k08
```

출력: 수거 성공률, 최대/평균 대기 시간, 도킹 위치·방향 오차, GPS 오차 vs 카메라 보정 후 오차.
`queue_manager` 시작 로그의 `t_max` 가 점수식의 기아 방지 상한이다: t_max = (w_r × (최대 사유 가중치 4.0 − 최소 1.0) + w_d × d_max) / w_t.
경북대 맵(100 / 0.5 / 1, d_max 1200 m) → 3000 s. `robot_params.yaml` 기본값(10 / 1 / 5, d_max 12.8 m) → 94 s.

단위 테스트 (rclpy 가 필요한 테스트는 ROS 2 환경이 아니면 건너뛴다 — `skipped`):

```bash
cd src/kickboard_robot && python3 -m pytest -q test/
```

---

## 6. Nav2 모드

1. `sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup`
2. 실행:

```bash
ros2 launch kickboard_sim bringup.launch.py nav:=nav2 scenario:=k08 map:=local rviz:=true start_delay:=15
```

Nav2 는 맵의 주행 지도(`maps/<맵>.yaml`)와 `config/nav2_params.yaml` 로 뜬다 (`sim.launch.py`).
**Nav2 모드는 이 VM에 Nav2가 없어 아직 실행해 보지 못했다** — `nav2_params.yaml` 은 예전 실내 맵 기준 초안이고, 자동차식 주행 제약도 반영하지 않았다.

## 7. 실제 카메라 + AprilTag 모드 (향후 확장)

> **팀 결정 (2026-11-12)**: 발표 범위의 인식은 `perception:=sim`(시뮬레이션 검출기)로 한다.
> 태그 검출 결과는 정답 위치로 만들고, 그 결과로 확인·위치 보정·도킹 로직을 검증한다.
> 지표 수치는 "시뮬레이션 검출 기준"으로 표기한다. 아래 모드는 지우지 않고 향후 확장용으로 남긴다.

태그 ID 는 킥보드 면마다 다르다: `킥보드 번호 + 150 × 면 번호(0~3)` (`collector_logic.face_tag_id`). 충전소 태그는 100.
지금 킥보드·충전소 모델에는 실제 tag36h11 텍스처가 없다. `perception:=apriltag` 를 쓰려면:
1. 면마다 tag36h11 이미지를 텍스처로 만들어 `gz_utils.scooter_sdf()` 와 충전소 모델에 입힌다.
2. `apriltag_adapter.py` 의 `normal_axis_sign` 을 실제 태그 프레임 방향에 맞춘다.
3. `ros2 launch kickboard_sim bringup.launch.py perception:=apriltag`

---

## 8. 맵 바꾸기

맵 하나 = world SDF + 주행 지도(+ 물리 지도 `_lidar`) + 맵 설정 (`launch/map_utils.py`).

| 맵 | 파일 | 만드는 스크립트 |
|---|---|---|
| `knu_campus` / `knu_campus_flat` | `worlds/<맵>.sdf`, `maps/<맵>.yaml`, `maps/<맵>_lidar.yaml`, `config/maps/<맵>.yaml`, `maps/knu_campus.json` | `scripts/build_knu_campus.py` |
| `knu_k00` ~ `knu_k32` (`map:=local`) | 같은 형식, 시나리오마다 | `scripts/build_scenario_worlds.py` |
| `street`, `street_cs` | 같은 형식 | `scripts/build_env.py` |
| `street_extended`, `campus_extended` | 같은 형식 (확장 프로필) | `scripts/build_extended_env.py` |
| `kickboard_world` (기본, 실내 10 × 8 m) | `worlds/kickboard_world.sdf`, `maps/kickboard_world.yaml`, `config/map_config.yaml` | `scripts/generate_map.py` (지도만) |

맵에 종속된 값(GPS 기준점, 로봇 스폰(=도킹) pose, 충전소 태그 pose, 주차·충전 구역과 슬롯, `mission_variant`, 맵별 노드 파라미터 `params`)은 맵 설정 yaml 한 곳에 있다.
지금 시나리오(k00~k32)는 경북대 맵만 쓴다. 다른 맵은 남아 있지만 이를 쓰는 시나리오가 저장소에 없다.

## 9. 역할 분담 (2026-11-12 조정, 파일은 현재 코드 기준)

PRD 8장의 역할을 다음처럼 조정했다.
- 미션(D)에서 주행을 떼어 C로 만들었다. 도킹(`dock_controller`)도 정밀 주행이라 C가 맡는다.
- 인식은 실제 카메라 대신 시뮬레이션 검출기를 유지하므로 (7장), `sim_tag_detector` 는 다른 시뮬 센서처럼 A가 맡는다. 수거 절차(`collector`)는 미션 흐름의 일부라 D가 맡는다.
- D와 E는 "만드는 사람"과 "확인하는 사람"으로 나눈다. D는 판단 로직과 수거 절차를 만든다. E는 인터페이스를 관리하고, 전체가 맞물려 도는지 확인하며, 숫자로 증명한다.
- E는 팀장(기술 리드)을 겸한다. 전체를 보는 자리라 일정·범위 결정·역할 사이 조율을 함께 맡는다.

| 역할 | 맡는 파일 (`src/kickboard_robot/kickboard_robot/` 기준) |
|---|---|
| A. 시뮬 환경·시나리오·데모 영상 | `kickboard_sim/` (world·모델·launch·맵 설정·시나리오·scripts), `scooter_fleet_sim.py`, `arm_loader.py`, `status_panel.py`, `sim_tag_detector.py`, `fake_base.py`, `gz_utils.py`, `terrain.py`, `ops_monitor.py`, `apriltag_adapter.py`(보류, 7장) |
| B. 요청·대기열 | `request_gateway.py`, `geo.py`, `queue_logic.py`, `queue_manager.py`, README·git (PRD는 E) |
| C. 주행·도킹 | `nav_bridge.py`, `kinematic_planner.py`, `reeds_shepp.py`, `campus_nav.py`, `planner.py`, `occupancy.py`, `surface.py`, `motion.py`, `sim_lidar.py`, `sim_localizer.py`, `dock_controller.py`, `config/nav2_params.yaml` |
| D. 미션 | `mission_manager.py`, `mission_manager_campus.py`, `mission_manager_station.py`, `mission_logic.py`, `collector.py`, `collector_logic.py`, `battery_manager.py`, `drop_zones.py` |
| E. 기술 리드 (인터페이스·통합 검증·일정) | `kickboard_interfaces/`, `analyze.py`, `kickboard_robot/test/`, `tools/`, `.github/`, PRD |

가공부 파일(`*_logic.py`)과의 관계는 [CONTRIBUTING.md](CONTRIBUTING.md), [docs/PIPELINE.md](docs/PIPELINE.md). 11-12 당시의 "다음 할 일" 표는 부록 A.

공통 규칙
- msg·srv·action 변경은 E를 거치고, 영향받는 담당과 같은 날 반영한다. `mission_manager` 가 쓰는 것을 바꿀 때는 D도 확인한다. E는 변경 요청에 하루 안에 답한다.
- `mission_manager*.py` 는 D만 고친다. 다른 사람은 D에게 요청한다.
- `/cmd_vel` 은 nav_bridge·dock_controller(C), collector·mission_manager(D, 도크 후진 등), arm_loader(A, 하차 끝 후진)가 함께 쓴다. 동시에 보내지 않는다.
- E는 회귀 테스트에서 찾은 문제를 담당자에게 알리고, 남의 코드를 직접 고치지 않는다.
- 두 역할에 걸친 일은 한 명이 맡고 다른 한 명이 확인한다. 누가 맡을지 애매하면 E가 정한다.
- 범위를 넓히는 일(Nav2, 실제 카메라, 새 기능)은 E의 조사 결과를 보고 주간 회의에서 채택·보류를 정한다.
- 코드를 공유하기 전에 각자 짧은 시나리오(예: k03 k04 k07, kinematic)를 돌려 통과를 확인한다 (KNU_COMMANDS.md 3번).

## 10. 알려진 한계

- **라이다**: 개발 VM(ogre1)에서 Gazebo gpu_lidar 는 모든 빔에 최소값 0.12 m 만 내서 쓸 수 없다. `sim_lidar` 가 정적(물리) 지도 + 킥보드 정답 위치·기울기 +
  시나리오 장애물·보행자(`/sim/obstacles`)로 360 빔을 쏴서 `/scan` 을 만든다 (gz·kinematic 공통, 경북대 맵 사거리 12 m).
  x86 + ogre2 PC 에서는 `gz_bridge.yaml` 에 /scan 을 다시 넣고 sim_lidar 를 빼면 실제 센서로 돌아간다.
  라이다 위치는 코드에서 (0.86, 0, 1.04) 로 처리하지만 모델 외형은 y −0.48 이다 (`docs/FIX_LIST.md` 12번).
- **위치 추정**: `nav:=simple` + Gazebo 에서는 `sim_localizer` 가 Gazebo 정답 위치로 map→odom 을 계속 보정한다 (완벽한 AMCL 가정). kinematic 모드는 정적 TF.
- **주행**: 자동차식(뒤축 회전, 최소 회전 반경 1.8 m, 제자리 회전 없음). 경로는 Hybrid A* + Reeds-Shepp (`kinematic_planner.py`), 큰 지도는 `campus_nav` 큰 경로 + 로봇 주변 70 m 창.
  계획이 안 되면 짧게 직진·후진해 자리를 바꾼 뒤 다시 계획하고, 두 번 실패하면 standoff 목표는 도착 방향 제약을 푼다.
  지도가 없거나 `kinematic_planning: false` 면 예전 방식(`motion.GoToController`)으로 간다. 전방 `obstacle_stop_dist`(0.15 m) 안에 장애물이 있으면 안전장치로 멈춘다.
- **인식**: `sim_tag_detector` 는 가림(occlusion)을 고려하지 않는다. 카메라 보정 위치는 태그 면에서 면별 고정 거리만큼 안쪽을 중심으로 근사한다.
- **적재·하차**는 **시각화용 운동학 애니메이션**이다. 관절은 Gazebo 관절 제어기로 실제로 움직이지만, 킥보드는 충돌체 없는 복사본(`cargo_<id>`)으로 바뀌고
  `arm_loader` 가 위치를 옮긴다. 집기 성공 여부나 무게는 시뮬레이션하지 않는다.
- **도킹**: 기본 `snap` 모드는 시뮬레이터에서 자리를 맞춘다 (3-1).
- 물리 스텝·RTF 를 올리면(`rtf:=4` 이상) PC 에 따라 로봇이 경로를 벗어나거나 멈칫거릴 수 있다. 그때는 `rtf` 를 낮춘다.
- Gazebo 에서만 드러나는 남은 문제와 수정 기록은 [docs/FIX_LIST.md](docs/FIX_LIST.md).

**이전 시나리오 정리 (12-08)**: `config/scenarios/`(s1~s19, 11-25 삭제)를 찾던 `run_gazebo.sh`, `run_all_gazebo.sh`, `tools/run_scenarios.py`, `tools/scenario_checks.py` 는 지웠다.
`scripts/check_env.py` 는 `config/scenarios_knu` 에서 시나리오를 찾고, 경북대 맵은 `campus_nav` 로 거리를 잰다 (`check_env.py --all`, 사용법은 [GAZEBO_COMMANDS.md](GAZEBO_COMMANDS.md)). `extended.launch.py` 에 s1~s9 를 주면 오류로 멈춘다 (s10~s19 만 실행).
경북대 시나리오는 `run_all_knu.sh`(= `scripts/run_knu_scenarios.py`) 를 쓴다.

## 11. 앞으로의 작업 규칙 (2026-11-17)

1. **작업 시작 전에 최신 main 을 받는다.** `git pull origin main` (자기 role 브랜치에서)
2. **하루 이상 PC 에만 두지 않는다.** 작업 단위가 끝나면 커밋하고 push.
3. **main 에는 PR 로만 합친다.** 자기 role 브랜치 → main 으로 PR, 병합 관리자가 확인 후 병합. 주 1~2회 이상.
4. **다른 담당자 파일은 직접 고치지 않는다.** 필요하면 담당자에게 요청하거나, 그 담당자 브랜치로 PR.
5. **커밋 전에 `git status`, `git diff` 로 확인한다.** 줄바꿈 변경, 테스트용 코드가 섞이지 않게.
6. Windows 사용자는 한 번 설정: `git config --global core.autocrlf input`

CI(`.github/workflows/ci.yml`)는 2026-11-25 부터 자동 실행을 껐다. 필요하면 GitHub Actions 탭 → ci → 'Run workflow' 로 직접 실행한다
(빌드 → 단위 테스트 → 벤치마크 → kinematic 경북대 시나리오 k03·k04·k07).

---

# 부록: 이전 기록

아래는 날짜별 기록이다. 당시 코드·시나리오(실내 `kickboard_world` 의 s1~s9 등) 기준이며, 그 시나리오 파일은 2026-11-25 삭제되어 지금은 다시 돌릴 수 없다.

## 부록 A. 역할별 다음 할 일 (2026-11-12 당시)

| 역할 | 다음 할 일 |
|---|---|
| A | 수업 맵 적용, 로봇팔 동작 다듬기, `sim_tag_detector` 현실화(벽·킥보드 가림, 넘어진 킥보드의 태그 방향), s7 장애물 정보를 C에 제공하는 부분 확인, 발표 데모 영상 촬영·편집(시나리오는 E가 선정) |
| B | 요청 임계값(45°, 15%) 확정, `w_r·w_t·w_d` 실험(s5), RViz 마커 다듬기, 문서·git·빌드 관리 |
| C | s7 장애물이 `sim_lidar` 에 잡히게 해서 회피 검증, Nav2를 쓰기로 정하면 설치·튜닝, 좁은 곳 회전 시 모서리 접촉 줄이기, 도킹 오차를 Gazebo 실제 위치로 측정 |
| D | 실패 경로(확인 실패, 하역 실패, 도킹 3회 실패, 주차 자리 부족) 검증, `/battery_low`·`/admin_alerts` 처리 결정, `capacity` 기본값 정리, F16·F17 |
| E | 인터페이스 리뷰 후 11주차 동결(이후 변경 창구), 매주 회귀 실행과 담당자 통보, `analyze` 로 지표 측정해 검증표 갱신, 발표 데모 시나리오 선정·rosbag, 추가 개발 기술 조사(실제 카메라 인식, Nav2 등)와 채택·보류 결정, 주간 회의·발표(12월 초) 역산 일정 관리, PRD를 실제 구현에 맞게 유지 |

(현재 코드 기준 참고: 킥보드 배터리 기준은 20%로 확정, `capacity` 는 코드 기본값 · `robot_params.yaml` · 경북대 시나리오 모두 2. 시나리오 장애물은 `/sim/obstacles` 로 `sim_lidar` 에 반영됨.)

## 부록 B. 검증 결과 (2026-11-10, 실내 맵 s1~s8)

kinematic 모드에서 시나리오별로 돌리고 `analyze` 로 계산한 값이다. s1·s3 은 Gazebo(Harmonic)에서도 돌렸다.

| 시나리오 | 결과 | 비고 |
|---|---|---|
| s1 단일 수거 | ✅ | 병합(OUT_OF_ZONE → FALLEN) 확인. Gazebo 에서도 통과, 도킹 1.0 cm / 0.7° |
| s2 이동 중 새 요청 | ✅ 3/3 | 처리 중 추가된 요청은 현재 대상 완료 후 재평가 |
| s3 만재 | ✅ 5/5 | 3대 → 하역·충전 → 2대. Gazebo 에서 벽까지 최소 거리 0.74 m (충돌 없음) |
| s4 배터리 부족 | ✅ 2/2 | 주행 중 20% → 대상 반납·복귀, 80% 충전 후 재개 |
| s5 aging | ✅ 7/7 | 먼 1번(LOW_BATTERY)이 대기 23~56 s 에 선택 (상한 t_max 84 s) |
| s6 확인 실패 | ✅ | 1번 회전 탐색 10 s 후 실패·관리자 알림, 2번 정상 수거 |
| s7 장애물 | ⏸ | Nav2 미설치로 미검증 |
| s8 자동 취소 | ✅ | 2번이 다시 세워지자 대기열에서 제거 |

- 도킹 오차: 최대 2.4 cm / 3.9° (목표 ≤ 5 cm, ≤ 5°)
- 위치 보정: GPS 평균 1.1~1.9 m → 카메라 보정 후 평균 0.04~0.09 m, 최대 0.12 m (목표 ≤ 0.2 m)
- 주의: VM 에 부하가 크면 rosbag 기록이 늦게 시작돼 앞부분 이벤트가 빠질 수 있다. 측정할 때는 시뮬레이션을 하나만 돌린다.

### 대기열 가중치 실험 (2026-11-15, B)

결론: **기본값 `w_r` 10 / `w_t` 1 / `w_d` 5 를 유지한다.** 세 조합 중 평균·최대 대기가 가장 짧았다.

t_max 가 보장하는 것은 "1번보다 t_max 이상 늦게 들어온 요청은 1번을 앞지르지 못한다"이다.
1번보다 먼저, 또는 t_max 안에 들어온 요청에는 밀릴 수 있고, 수거 도중에는 대상을 바꾸지 않는다(비선점).
그래서 "1번이 t_max 안에 선택"은 보장이 아니다. 기본 가중치에서도 1번은 116 s 만에 선택됐다 (t_max 84 s).

| w_r / w_t / w_d | t_max | 1번 선택까지 | 1번을 앞지른 요청 (접수 시각) | 보장 | 평균 대기 | 최대 대기 | 수거 |
|---|---|---|---|---|---|---|---|
| **10 / 1 / 5** | 84.0 s | 116 s | 2·3 (0 s), 5 (20 s), 4 (10 s), 6 (30 s) | O | **82.7 s** | **175 s** | 6/7 |
| 10 / 1 / 2 | 45.6 s | 124 s | 2·3 (0 s), 4 (10 s), 5 (20 s) | O | 123.2 s | 202 s | 6/7 |
| 10 / 2 / 5 | 42.0 s | 100 s | 2·3 (0 s), 4 (10 s), 5 (20 s) | O | 108.0 s | 179 s | 6/7 |

- 조건: `sim:=kinematic`, `nav:=simple`, 조합마다 1회. 가중치는 시작 직후 `/set_config` 로 바꿨다.
- 평균·최대 대기 = 접수부터 적재 완료까지 (`queue_manager` 로그의 `N: DONE (대기 Ns)`).
- 시나리오: s5 를 바꾼 실험용 배치. 1번 = (2.5, −3.0) 구역 B 안 배터리 8% (LOW_BATTERY), 넘어진 킥보드 2~7번 = s5 와 같은 자리에 0·0·10·20·30·40 s 에 등장.
  원래 s5 는 kinematic 에서 2번 수거가 16 s 에 끝나 대기열에 1번만 남고(가중치와 무관하게 바로 선택), 1번 (3.5, −3.0) 으로 가는 경로가 없어(`no path`) 실험에 쓸 수 없었다.
- 세 번 모두 4번 (−3.0, −2.6) 은 경로가 없어 `NEEDS_HUMAN` → 수거 6/7. 주행(C) 확인 필요.
- `w_d` 를 낮추면 먼 곳을 오가는 시간이 늘어 모든 지표가 나빠졌다. `w_t`=2 는 1번을 16 s 빨리 뽑지만 평균 대기가 25 s 늘었다.

### 경북대 맵 대기열 가중치 (2026-11-23, B) — 현재 맵 설정에 반영됨

결론: **경북대 맵(`knu_campus`, `knu_campus_flat`, `knu_k00`~`knu_k32`)은 `w_r` 100 / `w_t` 0.5 / `w_d` 1, `d_max` 1200 m 를 쓴다.**
교실 맵(s1~s9)은 기본값 10 / 1 / 5 그대로다. 맵 설정의 `params.queue_manager` 가 덮어쓴다.

- 기준: 거리와 넘어짐을 중점으로 본다. `w_d` = 1 이라 점수 1점 = 1 m.
- `w_r` 100: 사유 가중치 1 차이 = 100 m. 넘어짐(3.0)은 배터리 부족(1.0)보다 200 m, 불법 주차(2.0)보다 100 m 멀어도 먼저 뽑힌다.
  예전 10 / 1 / 1 에서는 20 m 만 멀어도 밀려서 사유가 거의 반영되지 않았다. 사유 순서(통행 방해 4.0 > 넘어짐 3.0 > 고장 2.5 ...)는 그대로다.
- `w_t` 0.5: 대기 1분 = 30 m (예전 60 m). 대기 시간보다 거리·사유를 먼저 본다.
- 기아 방지 상한 t_max = (100 × 3 + 1 × 1200) / 0.5 = 3000 s (예전 1230 s). 거리·사유 비중을 키운 대가다.
- 시나리오 거리 (도크 → 수거 대상, 직선): 중앙값 337 m, 최대 772 m. 한 시나리오 안 대상끼리 거리 차이 중앙값 76 m.

오프라인 비교 (직선 이동 1.5 m/s, 대당 30 s, 4대마다 도크 복귀로 단순화한 계산. 실제 주행 결과가 아니다):

| 시나리오 | 가중치 | 총 이동 | 평균 대기 | 최대 대기 | 넘어짐 평균 대기 |
|---|---|---|---|---|---|
| k16 (25대) | 10 / 1 / 1 | 7907 m | 38.3 분 | 90.2 분 | 40.6 분 |
| k16 | **100 / 0.5 / 1** | 7927 m | **36.6 분** | **88.7 분** | **27.1 분** |
| k16 | 100 / 1 / 1 | 9009 m | 41.5 분 | 100.7 분 | 32.7 분 |
| k00 (14대) | 10 / 1 / 1 | 4097 m | 20.4 분 | 47.9 분 | 39.8 분 |
| k00 | **100 / 0.5 / 1** | 4577 m | 24.8 분 | 51.4 분 | **7.6 분** |

- k32·k14 는 세 조합의 결과가 같았다.
- k00 은 넘어진 2대를 먼저 가느라 총 이동이 12 % 늘고 평균 대기가 4.4 분 늘었다.
- 시뮬레이션(`run_all_knu.sh`)으로 다시 확인할 것.

같은 킥보드 요청 병합 규칙 (`queue_logic.merge_reason`):
- 킥보드 판정끼리는 최신 상태를 따른다 (구역 안에서 넘어짐 → 다시 세워지면 배터리 부족으로 내려감). 예전과 같다.
- 사용자 신고(`OBSTRUCTION`, `REPORTED`)가 끼면 가중치가 높은 사유를 남긴다. 예전에는 넘어진 킥보드에 신고(2.0)가 들어오면 넘어짐(당시 3.0, 지금 2.5)이 신고로 덮여 순위가 내려갔다.
- 신고 위치는 GPS 오차가 커서, 이미 들어온 요청의 위치를 덮지 않는다.


## 부록 C. 통합 현황 (2026-11-17 · 11-23 · 11-25 병합 기록)

12-0 은 11-23~25 병합, 12-1 ~ 12-4 는 11-17 병합 당시 기록이다 (12-3 의 빠진 파일은 대부분 11-23 병합으로 들어옴).

> 이후 바뀐 것 (현재 코드): 경로 계획은 11-27 자동차식(뒤축 회전, 최소 회전 반경 1.8 m, 제자리 회전 없음) + Reeds-Shepp 로 바뀌었다 (`kinematic_planner.py`, `docs/PLAN_CARLIKE_DRIVING.md`).
> 아래 '운동학 제약 경로 계획 (11-25)' 의 Dubins·0.8 m·`pivot_at_ends` 는 당시 값이다. 로봇 모델도 SCOOTOVER v19 (적재 2칸)로 바뀌었다.

### 12-0. 2026-11-23 병합 (role_A · B · C · D 전부)

| 순서 | 브랜치 | 내용 | 병합 시 처리 |
|---|---|---|---|
| 1 | role_B (role_A 포함) | A: 경북대 캠퍼스 맵·시나리오 `scenarios_knu/` k00~k32, 도로 맵 s1~s19, 확장 프로필, `archive/`. B: 킥보드 배터리 기준 15→20%, 경북대 맵 가중치 100/0.5/1, 요청 병합 규칙 | fast-forward (충돌 없음) |
| 2 | role_C | 접근 지점 없음도 재시도, 실패 사유 구분(pose/scan unavailable, no safe approach point), 경로 없음 진단, sim_lidar 잡음 범위 제한 | `nav_bridge.py` 충돌: A 의 '가장 가까운 빈 자리' 대체 목표 + C 의 (목표, 사유) 반환 형식을 **둘 다 유지**. 경로 없음 로그는 A 의 상세판 |
| 3 | role_D | 가공부 분리(`*_logic.py`), 에너지 기반 배터리 판단, 하역 위치 막힘 처리, 근처 하역 D 구조 이식, 정렬 다른 각도 재시도, CI·PR 템플릿·CONTRIBUTING | `collector.py`: D 버전(A 패치 이미 포함). `motion.py`: D 의 히스테리시스(A 와 같은 진동 문제 수정이라 하나로). `mission_manager.py`: D 구조 + 배터리 20% |
| 4 | (공통) | 줄바꿈 renormalize (확장 프로필 CRLF 26개 → LF). `mission_logic` 기본값 20%, `lidar_logic.add_noise` 에 C 의 range_max 제한 반영 | 병합 커밋에 포함 |

검증 (ROS 없는 환경): 전체 `.py` 문법·pyflakes 통과, ROS 무관 pytest **54/56 통과**
(실패 2 = `test_sim_localizer_map_odom` rclpy 없음, `test_legacy_manifest_hashes` 확장 프로필 해시 — 둘 다 병합 전부터 실패. 해시는 아래에서 갱신),
`build_env.py` 재생성 결과가 저장소 파일과 동일. **Ubuntu 에서 `colcon build` · kinematic/Gazebo 회귀는 아직 안 함.**

추가 병합·수정 (11-23 저녁, role_E 에 반영):
- role_D `43cb2b1`(정렬 실패 시 기다렸다 같은 자리로) · `role_D_align_wait_knu`(같은 코드의 KNU 적용판) 병합
- 11-24: role_D `9b5efe9` 까지 병합 — 정렬 자리 채점(`align_spot_mode: scan`), 시작 때 배터리 계수 받은 뒤 대상 고르기, 위 호환 장치
- **D 의 `MissionManager` 구조 변경과 상속 클래스 3개(campus·station·extended) 호환** — 맞추지 않으면 경북대 시나리오가 시작하자마자 죽었음
  - 11-24: D 가 base 쪽에 호환 장치를 넣음 (`Cargo` 가 list 상속, `self.load`·`cargo_for`·`IDLE` 복구, 통째 교체 시 `Cargo` 로 감쌈).
    **base 는 D 방식을 기준으로 함** — 상속 클래스는 리스트처럼 써도 되고 `cargo.load`·`cargo.add`·`cargo.for_dest` 를 써도 됨
  - station: 충전 자리를 `ChargerSlots` 로 (예전 `charger_spots/occ/fifo` 는 base 가 안 씀 → 안 고치면 오류 없이 도크 옆 자리에 내리려 함)
  - 가짜 ROS 환경에서 경북대 하역 한 바퀴(일반·고장·충전 칸 3대), 충전소 하역·도크 비우기 동작 확인
- CI: `package.xml` 에 `python3-scipy` 추가, `test_navigation` 의 가짜 `free_spot` 을 A 의 인자에 맞춤
- 확장 프로필 해시 목록: 기본 파일을 일부러 고쳤으면 `python3 tools/update_legacy_hashes.py` 로 갱신하고 같이 커밋

운동학 제약 경로 계획 (11-25, `kinematic_planner.py`, nav_bridge simple 백엔드):
- 예전: 격자 A* 꺾은선 → 꺾이는 점마다 제자리 회전 후 직진. 지금: (x, y, 방향) Hybrid A* + 도착 자세는 Dubins 곡선 + 곡률 제한 추종
- 최소 회전 반경 `min_turn_radius` 0.8 m (추종 곡률 한계, 넘지 않음), 계획은 여유 1.25배(1.0 m)
- 경로 중간 제자리 회전 없음. 차동 구동이라 출발·도착점에서만, 회전할 공간이 있을 때만 제자리 회전 (`pivot_at_ends`)
- 좁은 곳은 후진 허용 (비용 2.5배, 전·후진 전환 벌점, `allow_reverse`)
- 충돌: 차체 1.6 x 0.74 m 를 원 3개로 덮어 경로 위 모든 자세(0.1 m 간격)를 정적 지도 + 라이다 장애물과 검사.
  인도(진입 금지)는 벽이 아님: 바퀴(구동축 중심)만 경계에서 0.47 m 떨어지면 되고 차체 앞부분은 나가도 됨 (팔 뻗는 자세)
- 계획이 2번(두 번째는 빠른 탐색) 안 되면 그 목표만 예전 방식으로 (`kinematic_planning: false` 로 끌 수 있음)
- 확인 (ROS 없이): 도로·실내·경북대 지도 무작위/시나리오 목표 150여 건 계획 성공, 차체 충돌 0, 추종 시뮬 이탈 최대 0.1 m,
  주행 곡률 한계 안. `test/test_kinematic_planner.py` 6개. **Gazebo 에서 실제 주행은 아직 확인 안 함**

이전 시나리오 삭제 (11-25): 경북대 시나리오(`config/scenarios_knu/` k00~k32)만 쓴다.
`config/scenarios/`(s1~s19), `archive/scenarios_indoor·campus·road_old` 삭제, 기본 시나리오 `k08`, CI 시나리오 테스트는 KNU k03·k04·k07.
확장 프로필(`extended.launch.py`, `scenarios_extended/`)은 그대로 두었지만 s1~s9 는 이제 없어서 돌지 않음 (12-08: s1~s9 를 주면 오류로 멈추게 바꿈, s10~s19 는 유지)

도킹 간단 모드 (11-25):
- `dock_controller` 에 `dock_mode` 추가 (`robot_params.yaml`). **기본 `snap`**: 충전소 앞까지 주행 → 도킹 자리로 들어간 뒤
  시뮬레이터에서 도킹 자리로 맞춤 (Gazebo `set_pose`, kinematic `fake_base` 의 `/sim/set_robot_pose`). 앞까지 못 가도 맞춰서 성공 처리
- `precise`: 설계대로 태그를 보며 정밀 진입 (발표에서 정밀 도킹을 보여 줄 때). 노드 구조·설계는 그대로
- snap 모드의 도킹 오차(거의 0)는 시뮬레이터에서 맞춘 값이므로, 정밀 도킹 성능 지표로 쓰려면 `precise` 로 측정할 것

확인 요청:
- **A**: `mission_manager_campus.py` 를 D 구조에 맞춘 것 (동작은 그대로, 적재함 다루는 방식만 바뀜). KNU 시나리오 회귀 한 번
- **C**: `nav_bridge.py` 병합 결과 (A 의 nearest_free 대체 목표가 C 의 재시도 흐름 안에서 도는지)
- **D · A**: `collector.py` 를 D 버전으로 정리한 것, `motion.py` 의 A 쪽 `_at` 방식을 D 히스테리시스로 대체한 것
- **D**: 새 `nav_logic.py` · `lidar_logic.py` 등 제안 파일은 아직 노드가 쓰지 않음. `nav_logic.choose_goal` 에는 A·C 의 최신 목표 선택(가장 가까운 빈 자리, 실패 사유)이 없음
- **전체**: D 의 CI(`.github/workflows/ci.yml`)는 모든 push 에서 돈다. scipy·해시 문제를 고쳐 통과함. 확장 프로필 유지·삭제는 아직 결정 필요

### 12-1. 이번에 main 에 합친 것

| 순서 | 브랜치 | 내용 | 병합 시 처리 |
|---|---|---|---|
| 0 | (공통) | `.gitattributes` 추가: 줄바꿈을 LF 로 고정 | Windows 에서 파일 전체가 CRLF 로 바뀌는 문제 방지 |
| 1 | role_B | 요청 임계값 45°/15% 확정, 가중치 10/1/5 유지 확정(실험 결과 10장), t_max 보장 범위 정정, RViz 대기열 마커 2줄(순위·대기 시간) | 충돌 없음 |
| 2 | role_C | `nav_bridge.py` 주행 안전 처리(동시 goal 거절, 센서 타임아웃, 미측정 빔 처리, 직선 offset 대체 제거, 정지 보장), `planner.py`(floor 좌표, 대각선 모서리 통과 금지, 미측정 빔이 장애물을 지우지 않음), `test_navigation.py` 17개, 타임아웃 파라미터 3개 | role_C 의 CRLF 변환(`0105a1e`)을 LF 로 정규화해서 합침. 실제 변경 5개 파일만 반영 |
| 2-1 | role_C | `motion.py` 의 테스트용 `"test2"` 줄 제거 (`8c746cd`, `358ea2a`) | 별도 커밋 |
| 3 | role_A | `scripts/build_env.py`(도로 맵 생성기), `scripts/check_env.py`(사전 점검), `GAZEBO_COMMANDS.md`, `docs/SIM_GUIDE.html` | 새 파일만 추가. 충돌 없음 |

### 12-2. 병합본 검증 결과

ROS 가 없는 환경에서 확인할 수 있는 것만 돌렸다. **Gazebo/ROS 실행 확인은 각 담당자가 Ubuntu 에서 해야 한다.**

| 항목 | 결과 |
|---|---|
| 전체 `.py` 문법 검사 (`py_compile`) | 통과 |
| `test/test_logic.py` | 8/9 통과. 실패 1개(`test_sim_localizer_map_odom`)는 `rclpy` 가 없는 환경 문제 |
| `test/test_navigation.py` 중 planner 테스트 4개 | 4/4 통과. 나머지 13개는 ROS 필요 (미실행) |
| `robot_params.yaml` 파싱 | 통과 (B 의 가중치 주석 + C 의 타임아웃 파라미터 모두 반영) |
| `build_env.py street` | 통과. world · 지도 2장 · 맵 설정 · 배치도 생성 |
| `check_env.py` | **실패**. C 담당 패치(`Costmap.set_physical`, `free_spot(keep_clearance=)`)가 아직 없음 → 12-3 참고 |

### 12-3. 아직 브랜치에 없는 파일 (담당자별 요청 목록)

`GAZEBO_COMMANDS.md`, `docs/SIM_GUIDE.html` 에 적혀 있지만 어떤 브랜치에도 없는 것들이다.
**이것들이 들어와야 `GAZEBO_COMMANDS.md` 의 명령(s10~s19 등)이 그대로 동작한다.**

#### role_A (haein0248)

- [ ] 시나리오 `s10_road_collect` ~ `s19_peak_stream` (10개)
- [ ] 시나리오 `s1` ~ `s9` 도로판 (좌표·배터리 초기값·s5 구성 변경. 지금 main 에는 실내판만 있음)
- [ ] `run_gazebo.sh`
- [ ] launch 수정, `map_utils.py`
- [ ] `scooter_fleet_sim.py`, `gz_utils.py`, `fake_base.py` 수정 (새 토픽 `/sim/obstacles` 포함)
- [ ] 도로 맵 생성물: `worlds/street.sdf`, `maps/street*.pgm|yaml`, `maps/street_layout.*`, `config/maps/street.yaml` (`build_env.py` 로 생성 가능하지만 launch 가 참조하므로 커밋 필요)
- [ ] `src/kickboard_sim/archive/` (실내 시나리오 17개, 캠퍼스 시나리오 6개, 캠퍼스 맵)
- [ ] 다른 담당자 파일 패치 4개 (`my_ws/patches_for_team/`) → 아래 각 담당자에게 전달하거나 해당 브랜치로 PR

#### role_C (monn098) — A 가 만든 패치 반영

- [ ] `C_nav_lidar.patch`: 인도 진입 금지(`set_physical`, `keep_clearance`), 도킹 방향 맞춤, 스캔 시각 보정, 가까운 빈 자리, 장애물 스캔 반영
  - 이미 main 에 들어간 C 의 `nav_bridge.py` · `planner.py` 변경과 **같은 파일**이므로, 최신 main 위에서 합쳐야 한다
  - 이것이 들어와야 `check_env.py` 가 동작한다
- [ ] `motion.py`, `sim_lidar.py`, `common.py` 수정 (A 문서 기준)

#### role_D — A 가 만든 패치 반영

- [ ] `D_collector_mission.patch`: `collector.py` · `mission_manager.py` (팔 도달 거리 확인, 상태 되돌아감 수정)

#### role_B (Lamelo0721)

- [ ] 가중치 실험에 쓴 **s5 변형 시나리오 파일** (10장 "s5 를 바꾼 실험용 배치". 재현용)
- [ ] A 가 만든 `B_queue_manager.patch`(보고 끊긴 대기 항목 자동 취소) 반영 여부 결정
  - `queue_manager.py` 는 이번에 B 의 마커 변경이 들어갔으므로 최신 main 위에서 합쳐야 한다
- [ ] `B_README_additions.patch` 는 A 문서상 "옛 내용"이라 반영 불필요

#### 출처 확인 필요 (팀 전체)

- [ ] 11/16 22:31 A 의 워크스페이스에 추가된 **"확장 프로필"**: `extended.launch.py`, `extended_*.py` 노드 8개, `config/scenarios_extended/`(별도 s10~s19), `street_extended` · `campus_extended` 맵, 테스트 `test_legacy_manifest_hashes`
  - 누가 만들었는지, A 의 s10~s19 와 어느 쪽을 기준으로 할지 정해야 한다 (이름이 겹침)

### 12-4. 결정이 필요한 것

1. **C: 대기 시간 기준.** `nav_bridge.py` 가 `sleep_sim`(시뮬 시간) 대신 `time.sleep`(실제 시간)을 쓴다. 시뮬을 느리게/일시정지하면 대기·타임아웃이 시뮬 시간과 어긋난다. 센서 타임아웃은 의도(파라미터 주석)로 보이지만 주행 루프 주기까지 실제 시간인 것이 맞는지 확인.
2. **B·C: s5 의 `no path`.** B 의 가중치 실험에서 4번 (−3.0, −2.6), 원래 s5 1번 (3.5, −3.0) 까지 경로가 없었다. C 의 대각선 통과 금지가 들어간 지금 main 에서 다시 확인.
3. **A · 확장 프로필 중 기준 결정** (12-3 마지막 항목).

