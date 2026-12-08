# Gazebo 실행 명령 (Ubuntu 22.04 · ROS 2 Humble · Gazebo Harmonic)

경북대 캠퍼스 시나리오(`config/scenarios_knu/` k00~k32) 기준. 시나리오별 명령 전체 목록과 일괄 실행은 [KNU_COMMANDS.md](KNU_COMMANDS.md).
워크스페이스 = clone 한 `ROS_TermProject` 폴더. 아래 `cd` 경로는 자기 PC 의 위치로 바꾼다.

> 예전 실내·도로 시나리오(s1~s19, `config/scenarios/`)는 2026-11-25 삭제됐다. 그 시나리오용 `run_gazebo.sh`, `run_all_gazebo.sh` 도 12-08 에 지웠다.

## 1. 처음 한 번 (또는 코드를 고친 뒤)

```bash
cd ~/ROS_TermProject          # clone 한 위치
source /opt/ros/humble/setup.bash
colcon build
source install/setup.bash
```

`colcon build` 를 하지 않으면 고친 코드·시나리오가 반영되지 않는다.

## 2. 시나리오 실행

새 터미널을 열 때마다 아래 세 줄을 먼저 한다.

```bash
cd ~/ROS_TermProject
source /opt/ros/humble/setup.bash
source install/setup.bash
```

그다음 시나리오 하나를 골라 실행한다 (한 번에 하나만. 끝나도 자동으로 꺼지지 않으므로 Ctrl+C).

```bash
ros2 launch kickboard_sim bringup.launch.py scenario:=k08 map:=local rtf:=4 start_delay:=15   # 시나리오 전용 작은 world, 4배속 (권장)
ros2 launch kickboard_sim bringup.launch.py scenario:=k00 start_delay:=15                     # 캠퍼스 전체 world (평지판, 무거움)
ros2 launch kickboard_sim bringup.launch.py scenario:=k01 sim:=kinematic                      # Gazebo 없이 로직만
ros2 launch kickboard_sim bringup.launch.py scenario:=k01 map:=knu_campus start_delay:=15     # 언덕 지형 world
```

`scenario:=k00` ~ `k32`. 맵은 `map` 인자 → 없으면 시나리오의 `map` 키(대부분 `knu_campus_flat`, k25 는 `knu_campus`).
`map:=local` 은 그 시나리오 주변만 잘라 만든 `knu_<시나리오>` world 다.

## 3. 옵션 (명령 뒤에 붙인다)

| 붙이는 것 | 뜻 |
|---|---|
| `map:=local` | 시나리오 전용 작은 world (킥보드·관련 구역·근처로 옮긴 로봇 도크만) |
| `rtf:=4` | Gazebo 4배속 (모든 노드가 시뮬레이션 시간을 따름). 로봇이 경로를 벗어나면 2~3 으로 낮춘다 |
| `rviz:=true` | RViz 도 함께 띄움 (킥보드 상태 색, 경로, 목적지 화살표, 구역, 대기열 마커, 스캔) |
| `gui:=false rviz:=true` | Gazebo 화면 없이 RViz 로만 봄 (PC 가 느릴 때) |
| `gui:=false sensors:=false` | 화면 없이 로그만 (SSH) |
| `sim:=kinematic rviz:=true` | Gazebo 없이 로직만 빠르게 |
| `arm:=false` | 적재·하차 애니메이션 대신 정지 시간으로 (빨리 보고 싶을 때) |
| `follow:=false` | Gazebo 카메라가 로봇을 따라가지 않음 |
| `speed:=2.0` | 로봇 최고 속도 m/s 덮어쓰기 (기본 = 맵 설정 1.2) |
| `start_delay:=15` | Gazebo 가 늦게 뜨는 PC 에서 노드 시작을 늦춤 (기본 6초. 캠퍼스 world 는 15, 로봇이 안 생기면 20) |

예:

```bash
ros2 launch kickboard_sim bringup.launch.py scenario:=k13 map:=local gui:=false rviz:=true
```

## 4. 실행 중 확인 (다른 터미널, 2장의 세 줄 먼저)

```bash
ros2 topic echo /ops_status          # 지금 하는 일·어디로·왜·목적지·정렬 결과 (JSON)
ros2 topic echo /robot_status        # 로봇 상태·배터리·적재 수
ros2 topic echo /queue_status        # 대기열과 점수
ros2 topic echo /mission_events      # 이벤트 로그 (수거, 하역, 실패)
ros2 topic echo /zone_occupancy      # 거치대 슬롯 점유
ros2 topic echo /admin_alerts        # 관리자 알림 (사람이 처리할 건)
ros2 param set /arm_loader time_scale 2.0   # 적재·하차 동작을 2배 느리게
```

Gazebo 오른쪽 아래 "Kickboard status" 패널에서 Echo 를 누르면 맨 위에 `[지금]`, `[이유]`, `[적재]`, `[결과]` 줄과 킥보드별 상태가 나온다.

정상 진행 순서: 킥보드 배치 → `[상태] IDLE -> SELECTING -> NAVIGATING` → `VERIFYING` → `LOADING` → (반복, 적재함 2칸)
→ `DROPPING`(슬롯·충전 스탠드·고장 칸에 한 대씩) → … → `RETURNING` → `DOCKING` → `CHARGING` → `IDLE`. 할 일이 없어 `IDLE` 이 이어지면 끝.

Gazebo 카메라를 고정 화면으로 보려면 (시나리오가 바뀌면 다시 따라가므로 그때마다):

```bash
gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req 'data: ""'
```

## 5. 결과 · 지표 기록

통과 판정·리플레이 (`ops_monitor` 기록 `~/.ros/kickboard_ops/<시나리오>_<시각>.jsonl` 사용):

```bash
python3 src/kickboard_sim/scripts/check_knu_runs.py      # 시나리오별 통과/부분
python3 src/kickboard_sim/scripts/build_ops_replay.py    # -> results/ops_replay.html
xdg-open results/ops_replay.html
```

리플레이: 캠퍼스 지도 위 로봇 이동·킥보드 상태 변화 재생(×1~×60), '지금 로봇은' 카드(어디로·왜·대상·목적지·적재함),
정리 결과(정렬 완료 수·진행률), 이벤트 흐름, 킥보드별 결과 표(처음 상태 → 사유 → 보낸 곳 → 정렬 칸 → 완료 시각).

PRD 7장 지표 (rosbag):

```bash
ros2 bag record -o bags/k08 /mission_events /robot_status /queue_status
```

시나리오가 끝나면 Ctrl+C 후:

```bash
ros2 run kickboard_robot analyze bags/k08
```

## 6. 자주 나는 문제

| 증상 | 조치 |
|---|---|
| `Package 'kickboard_sim' not found` | `source install/setup.bash` 를 안 했다 (2장의 세 줄) |
| 고친 내용이 반영 안 됨 | `colcon build` 후 `source install/setup.bash` |
| 로봇이 안 생김 | world 를 불러오는 데 시간이 걸린다. `start_delay:=20`. 로봇 생성은 4초·12초 뒤 두 번 요청한다 |
| 로봇이 경로를 벗어나거나 멈칫거림 | `rtf` 를 낮춘다 |
| Gazebo 창이 안 뜨거나 바로 꺼짐 | `gui:=false` 로 서버만, 또는 `sim:=kinematic` |
| 이전 Gazebo 가 남아 로봇이 두 대 보임 | `pkill -f "gz sim"` 후 다시 실행 |

## 7. 맵·시나리오를 고칠 때

```bash
python3 src/kickboard_sim/scripts/build_knu_scenarios.py     # 시나리오 YAML + README + catalog 다시 생성 (좌표·로봇 접근·조건 검사)
python3 src/kickboard_sim/scripts/build_scenario_worlds.py   # 시나리오 전용 작은 world (k08 처럼 골라서도 됨)
python3 src/kickboard_sim/scripts/build_knu_campus.py        # 캠퍼스 맵 전체 (약 40초)
colcon build && source install/setup.bash
```

생성 스크립트는 `opencv`(cv2)·numpy·scipy·yaml 이 필요하다.

## 8. 경북대 캠퍼스 맵 (`knu_campus`) — 역할 ① 맵 제작

경북대 대구캠퍼스 전체(약 1.2 × 1.2 km)를 실제 크기로 만든 맵이다. 건물 94동(공식 안내판 번호·이름, 5개 구역 색), 도로·보행로·계단,
일청담·운동장·테니스장, SRTM 고도로 만든 언덕·경사, 일반 주차구역 31곳과 충전 주차구역 5곳, 로봇 충전소 차고가 들어 있다.

### Gazebo 로 보기 (노드 없이 맵만)

```bash
colcon build --packages-select kickboard_sim
source install/setup.bash
export GZ_SIM_RESOURCE_PATH=$(ros2 pkg prefix kickboard_sim)/share/kickboard_sim/models
gz sim $(ros2 pkg prefix kickboard_sim)/share/kickboard_sim/worlds/knu_campus.sdf        # 지형 포함
gz sim $(ros2 pkg prefix kickboard_sim)/share/kickboard_sim/worlds/knu_campus_flat.sdf   # 같은 배치, 평지
```

- 캠퍼스가 커서 처음 화면은 멀리 보인다. 오른쪽 Entity Tree 에서 모델을 골라 **Move to** 하면 가까이 간다.
- 웹 2D/3D 지도: `src/kickboard_sim/maps/knu_campus_viewer.html` 을 브라우저로 연다 (인터넷 필요: three.js CDN).
- 문서용 2D 지도: `src/kickboard_sim/maps/knu_campus_2d.png`

### 맵을 고칠 때 (`scripts/build_knu_campus.py`)

- world·메시·지도·맵 설정·2D 지도·웹 지도를 모두 다시 만든다 (약 40초). 그다음 `build_scenario_worlds.py` 로 작은 world 도 다시 만든다.
- 충전구역 후보 8곳: `CHARGING_SITES` (C1~C8, 기준 건물·장소). 후보에서 `SITE_MATCH_M`(45 m) 안에 앱 주차 가능 구역이 있으면 그 구역을, 없으면 새 구역을 만든다.
  그 뒤 `DELETED_ZONES`(C1, C3, P19, P23)를 빼고, `GENERAL_FROM_CHARGING` 으로 C6 을 일반 구역 P33(공대9호관)으로 바꾼다.
- 거치대 칸 수: `PARK_SLOTS`(정상 8) · `BROKEN_SLOTS`(고장 분류 2, 반대 방향) · `CHARGE_SLOTS`(충전 8 = Kickspot 2대)
- 로봇 도크 위치: `ROBOT_DOCK_ANCHOR` (본관 100 옆, 차고 모델 `scootover_robot_station`)
- 한글이 깨진 2D 지도가 나오면: `sudo apt install fonts-noto-cjk`

### 만든 파일 (`src/kickboard_sim/`)

| 파일 | 내용 |
|---|---|
| `worlds/knu_campus.sdf`, `knu_campus_flat.sdf` | Gazebo world (지형 / 평지). world 프레임 = map 프레임, 지형 z 는 로봇 도크 = 0 |
| `models/knu_campus/meshes/` | 지형(텍스처: 도로·보행로·잔디·등고선·주차 칸), 건물(구역 색), 거치대 메시. `_k00`~`_k32` 는 작은 world 용 |
| `config/maps/knu_campus.yaml`, `knu_campus_flat.yaml` | GPS 기준점, 로봇 도크·충전소, `parking_zones`(일반) · `charging_zones`(충전): 폴리곤 · 거치대 · 로봇 접근 자리 · 슬롯(x, y, z, yaw, role), `mission_variant: campus`, 맵별 노드 파라미터 `params` |
| `maps/knu_campus.png/yaml` | 주행 지도 0.25 m (건물·물·캠퍼스 밖 + 운동장·계단 진입 금지) |
| `maps/knu_campus_lidar.png/yaml` | 물리 지도 (건물·물·캠퍼스 밖만). `sim_lidar` 와 진입 금지 구분에 씀 |
| `maps/knu_campus.json` | 모든 레이어 + 고도 격자 + 등고선 + 구역·슬롯. `nav_bridge` 큰 경로, 지형 높이, 시각화·시나리오용 |
| `maps/knu_campus_src/` | 원본: OSM 캠퍼스 데이터, 앱 주차 가능 구역 이미지와 정합 결과, SRTM 고도 |

### 구역 규칙

- **일반 주차구역 31곳**(P01~P33, P19·P23 없음) = 킥보드 앱의 주차 가능 구역을 OSM 경계에 맞춰 옮긴 것(바닥에 반투명 파랑). 거치대 없이 바닥 칸(정상 8 + 고장 분류 2)만 있다. P33 은 공대9호관.
- **충전 주차구역 5곳**(바닥에 반투명 민트): C2 편의점 인근(복지관), C4 글로벌플라자 광장, C5 인문대 쪽, C7 테니스장 쪽, C8 대운동장 쪽. 충전 스탠드 8칸 (Kickspot 4구 2대).
- 로봇은 평소 인도(보행로·횡단보도, 없으면 차도 바깥 길가)로 다니고, 차도는 목표가 차도에 있을 때만 그 근처에서 나간다 (`surface.py`: 1 m 당 비용 인도 1, 길가 1.25, 그 밖 2, 차도 8).
  큰 경로는 1 m 격자 그래프 Dijkstra, 로봇 주변 70 m 창 안은 코스트맵 경로 계획 (`campus_nav.py`).
- 슬롯 `yaw` 는 킥보드 앞(핸들)이 향하는 방향. 정상·충전 칸은 거치대 안쪽(길 반대)을, **고장 분류 칸은 반대 방향**을 향한다.
- `robot_access` = 로봇이 길 위에 서서 슬롯에 닿는 자리.

## 9. 경북대 캠퍼스 시나리오 (`config/scenarios_knu/`) — 역할 ③ 시나리오 설계

시나리오 33개(k00~k32): A 상태별 기본 8 · B 복합 판단 4 · C 수용량·적재량 7 · D 운영 중 돌발상황 13 · E 운영 환경 1(k00).
상황·임무·킥보드별 예상 처리·통과 기준은 `src/kickboard_sim/config/scenarios_knu/README.md`, 지도로 보려면 같은 폴더 `catalog.html`.

- 시나리오는 장소(건물 출입구, 보행로, 잔디, 슬롯)로 정의하고 `build_knu_scenarios.py` 가 캠퍼스 맵에서 좌표를 고른다. 좌표를 직접 고치지 말고 스크립트를 고친다.
- 기본 형식(scooters·events·robot)에 캠퍼스 필드를 더했다: `fault`, `slot`, `charging`, `silent`, `false_report`, `overrides.charging_capacity`,
  이벤트 `report`·`fault`·`park`·`stand_fault`·`zone_closed`·`gps_drift`·`robot_fault`, 이벤트 속성 `after_drop`.
  모두 `scooter_fleet_sim`·`mission_manager_campus` 에 구현되어 있다 (id 없는 이벤트는 `/sim/campus_events` 로 미션 관리자에게 간다).

## 10. 캠퍼스 시나리오 전체 확인 + 전체 리플레이 (`run_all_knu.sh`)

```bash
./run_all_knu.sh --gui --rtf 4            # k00~k32 전부 Gazebo 화면 + 4배속, 하나씩 (권장)
./run_all_knu.sh --gui --rtf 4 k32 k08 k13 # 고른 것만 (발표 데모)
./run_all_knu.sh                          # 화면 없이 (Gazebo 서버만)
./run_all_knu.sh --speed 2.5              # 로봇 속도를 올려 빨리
./run_all_knu.sh --kinematic -j 4         # Gazebo 없이 로직만, 4개 동시에
```

- 기본은 시나리오 전용 작은 world (`map:=local`). 캠퍼스 전체는 `--full`.
- 로봇이 대기(IDLE)로 돌아온 뒤 `--grace`(기본 200초) 동안 새 일이 없으면 그 시나리오를 끝내고 다음으로 넘어간다. 최대 `--limit`(기본 3600초).
- 끝나면 `results/knu_<날짜_시각>/summary.txt`(시나리오별 통과/부분, 어긋난 킥보드) 와 `results/ops_replay.html`(전체 리플레이)을 만든다. 시나리오별 로그는 같은 폴더.
- 요약·리플레이만 다시: `python3 src/kickboard_sim/scripts/check_knu_runs.py` → `python3 src/kickboard_sim/scripts/build_ops_replay.py`

## 11. 시나리오 전용 작은 world (`map:=local`)

캠퍼스 전체 world 는 무겁고 이동 거리가 길다. 시나리오마다 그 주변만 잘라 만든 작은 world(`knu_k00`~`knu_k32`)를 쓴다.

- 범위: 킥보드 · 이벤트 위치 · 관련 구역 · 로봇 도크 + 여유 40 m. 로봇 도크는 시나리오 킥보드들 근처 길가로 옮긴다.
- 바닥 충돌은 평면 하나, 건물·거치대는 범위 안의 것만. 경로 그래프는 캠퍼스 전체 것을 그대로 쓴다 (좌표 동일).
- 다시 만들기: `python3 src/kickboard_sim/scripts/build_scenario_worlds.py` (시나리오를 고친 뒤, `k08 k13` 처럼 골라서도 됨)

## 12. 이전 맵 (저장소에 남아 있음)

지금 시나리오는 경북대 맵만 쓴다. 아래 맵은 파일과 생성 스크립트가 남아 있지만 이를 쓰는 시나리오가 저장소에 없다 (시나리오 YAML 절대경로를 주면 띄울 수는 있다).

| 맵 | 내용 | 생성 |
|---|---|---|
| `kickboard_world` | 실내 10 × 8 m (맵 설정이 없을 때 기본 맵, `config/map_config.yaml`) | `scripts/generate_map.py` (지도만) |
| `street` | 도로 맵 | `scripts/build_env.py street` |
| `street_cs` | 같은 도로 + 킥보드 충전소(CS) 따로. `mission_variant: station` → `mission_manager_station` | `scripts/build_env.py` |
| `street_extended`, `campus_extended` | 40 × 30 m 확장 프로필 맵 (`extended.launch.py`, `config/scenarios_extended/README_KO.md`) | `scripts/build_extended_env.py` |

`scripts/check_env.py <맵> [시나리오...]` 로 맵·시나리오 배치를 점검할 수 있다. 시나리오는 `config/scenarios_knu` 의 이름(`k08`) 또는 절대 경로, `--all` 은 `config/scenarios_knu` 전체 (시나리오마다 YAML 의 `map`).
경북대 맵(맵 설정에 `map_json` 이 있는 맵)은 nav_bridge 와 같은 `campus_nav` 큰 경로(1 m 격자)로 충전소 → 구역 접근 지점·킥보드 옆 빈 자리까지 거리를 잰다.
`NG` 가 의도한 것인지(예: k26 계단 위 킥보드는 로봇이 못 가는 시나리오) 확인한다.

```bash
python3 src/kickboard_sim/scripts/check_env.py knu_k08 k08     # 맵 + 시나리오 하나
python3 src/kickboard_sim/scripts/check_env.py --all           # 경북대 시나리오 33개 (몇 초)
```
