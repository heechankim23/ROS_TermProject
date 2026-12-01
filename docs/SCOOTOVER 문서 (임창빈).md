[SSCOOTOVER Docs](#/intro) v1.0 · 2026-11-29

# 시작하기

SCOOTOVER 를 처음 접하는 사람을 위한 목차입니다.

이 프로젝트가 무엇을 하는 로봇인지 소개하고, 워크스페이스를 설치·빌드한 뒤 시나리오 하나를 직접 돌려 보는 데까지 안내합니다. 처음이라면 아래 순서대로 읽으면 됩니다.

## 이 목차의 페이지

# SCOOTOVER — 공유 킥보드 자율 수거·충전 로봇

수거 요청을 받으면 스스로 찾아가 킥보드를 확인하고 실어서, 상태에 맞는 구역(일반 · 충전 · 고장 분류)에 세워 두고 도크로 돌아와 충전하는 ROS 2 시스템입니다.

![킥보드 2대를 실은 SCOOTOVER 수거 로봇과, 뒤쪽 킥스팟에 꽂힌 킥보드 3대](img/thumbnail.jpg)

경북대학교 캠퍼스를 옮긴 시뮬레이션 맵 위에서, 사람이 개입하지 않고 **요청 접수 → 대기열 → 접근 → 카메라 확인 → 적재 → 하역 → 충전** 까지 한 바퀴를 돕니다. 노드와 인터페이스는 시뮬레이터와 분리되어 있어, 같은 코드를 Gazebo Harmonic 과 가벼운 kinematic 모드에서 모두 실행할 수 있습니다.

## 무엇을 하나요

📥

**요청 접수와 대기열**킥보드 펌웨어 판정(넘어짐·구역 밖·배터리)과 사용자 신고를 받아 점수식으로 순서를 정합니다.

🧭

**자동차식 주행**제자리 회전 없이, 최소 회전 반경 1.8 m 의 Hybrid A\* + Reeds-Shepp 경로로 인도를 우선해 다닙니다.

📷

**현장 확인**AprilTag 로 실물 여부와 정확한 위치를 확인하고 GPS 오차를 보정합니다.

🦾

**로봇팔 적재·하역**후진해서 뒤 경사로와 로봇팔로 킥보드를 싣고(넘어졌으면 세워서), 일반 칸에는 뒤로 내리고 충전 거치대에는 앞으로 꽂습니다.

🔋

**배터리·도킹**복귀 기준 20% 에서 도크로 돌아가 충전하고, 80% 가 되면 남은 일을 이어 갑니다.

📊

**지표와 리플레이**시나리오 33개를 자동 실행하고 통과 여부와 브라우저 리플레이를 만듭니다.

## 어디서부터 읽나요

[**처음이라면 →**설치와 빌드, 그리고 시나리오 하나를 돌려 보는 빠른 시작.](#/install) [**구조가 궁금하면 →**패키지·노드 구성과 데이터 흐름, 미션 상태 머신.](#/architecture) [**직접 해 보려면 →**시나리오 실행, 상태 보기, 수동 요청, 결과 분석 튜토리얼.](#/tut-run) [**값을 찾으려면 →**launch 인자, 토픽·서비스·액션, 파라미터, 시나리오 목록.](#/ref-launch)

## 개발 환경

| 항목 | 버전 / 내용 |
| --- | --- |
| OS | Ubuntu 22.04 (arm64 VM 및 x86 PC) |
| ROS | ROS 2 Humble |
| 시뮬레이터 | Gazebo Harmonic (gz sim 8) + `ros_gz` 소스 빌드 |
| 언어 | Python (rclpy) — 모든 노드 직접 구현 |
| 선택 | Nav2, apriltag_ros (기본 모드에서는 필요 없음) |

# 설치와 빌드

워크스페이스를 받아 빌드하고, 새 터미널마다 환경을 불러오는 방법입니다.

## 준비물

ROS 2 Humble, Gazebo Harmonic, `ros_gz` 가 설치되어 있고 `~/.bashrc` 에서 source 된다고 가정합니다. 기본 모드에는 추가 설치가 필요 없습니다.

## 빌드

1. **워크스페이스로 이동** 이 문서의 모든 명령은 저장소를 clone 한 `ROS_TermProject` 폴더 안에서 실행한다고 가정합니다.

   ```
   cd ~/Desktop/ROS_TermProject
   ```
2. **colcon 빌드**

   ```
   colcon build --symlink-install
   ```

   패키지 세 개만 빠르게 빌드하려면:

   ```
   colcon build --packages-select kickboard_interfaces kickboard_robot kickboard_sim
   ```
3. **환경 불러오기** — 새 터미널을 열 때마다 합니다.

   ```
   source install/setup.bash
   ```

**코드를 고친 뒤에는 꼭 다시 빌드**

이 환경에서는 `--symlink-install` 이어도 Python 노드(`kickboard_robot`) 파일이 `install/` 로 **복사**됩니다. 다시 빌드하지 않으면 예전 코드가 실행됩니다. launch · YAML · SDF 는 링크라 바로 반영됩니다.

## 선택 설치

해당 모드를 쓸 때만 필요합니다.

```
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup   # nav:=nav2
sudo apt install ros-humble-apriltag-ros                         # perception:=apriltag
```

## 설치 확인

시뮬레이션을 띄우지 않고 단위 테스트로 가공부 로직을 먼저 확인할 수 있습니다. 빌드 후 환경을 불러온 터미널에서 실행합니다 (`test_navigation.py` 가 ROS 패키지를 import 합니다). 2026-11-29 기준 117개 통과.

```
source install/setup.bash
cd src/kickboard_robot && python3 -m pytest -q test/
```

**팁**

SSH 처럼 디스플레이가 없는 터미널에서 Gazebo 를 띄우면 `Couldn't open X display` 로 죽습니다. 데스크톱 터미널에서 실행하거나 `gui:=false sensors:=false`, 또는 `sim:=kinematic` 을 씁니다.

# 빠른 시작

5분 안에 시나리오 하나를 Gazebo 에서 돌려 보고, 로봇이 킥보드를 수거하는 장면을 확인합니다.

1. **환경 불러오기**

   ```
   source install/setup.bash
   ```
2. **발표 데모 시나리오 실행** k08 은 한 장소에 상태가 다른 킥보드 7대가 있는 시나리오입니다. 주변만 잘라 만든 작은 world 에서 4배속으로 돕니다.

   ```
   ./run_all_knu.sh --gui --rtf 4 k08
   ```
3. **Gazebo 에서 지켜보기** world 를 불러온 뒤 (십여 초) 로봇이 도크에서 출발합니다. 카메라는 로봇을 따라갑니다. 오른쪽 아래 **Kickboard status** 패널에서 **Echo** 를 누르면 `[지금]` `[이유]` `[적재]` `[결과]` 줄이 1초마다 갱신됩니다.
4. **결과 보기** 로봇이 도크로 돌아와 대기하면 자동으로 끝나고 요약과 리플레이가 만들어집니다.

   ```
   cat results/knu_*/summary.txt | tail -20
   xdg-open results/ops_replay.html
   ```

**더 가볍게 돌리려면**

VM 이 느리면 Gazebo 없이 로직만 확인하세요. 4개를 동시에 돌려도 가볍습니다.

```
./run_all_knu.sh --kinematic -j 4 --speed 3.0
```

## 다음 단계

- [시나리오 실행하기](#/tut-run) — 여러 시나리오를 묶어서 돌리고 옵션을 조절합니다.
- [시스템 구조](#/architecture) — 방금 본 동작 뒤에서 어떤 노드가 무엇을 하는지.

# 개념

시스템이 어떻게, 왜 그렇게 동작하는지 설명하는 목차입니다.

명령어를 따라 하기보다 구조를 이해하는 데 초점을 둡니다. 패키지와 노드가 어떻게 연결되는지, 로봇이 어떤 순서로 판단하고 움직이는지, 요청의 우선순위와 킥보드의 목적지, 배터리 판단은 어떻게 정해지는지 등을 다룹니다. 코드를 고치거나 발표를 준비할 때 먼저 읽어 두면 좋습니다.

## 이 목차의 페이지

# 시스템 구조

세 개의 패키지와 15개 안팎의 노드가 토픽·서비스·액션으로 연결됩니다.

## 패키지

| 패키지 | 내용 |
| --- | --- |
| `kickboard_interfaces` | **약속 문서.** 노드끼리 주고받는 데이터의 모양 정의. msg 8 · srv 7 · action 5. 노드 사이의 계약 (11주차 동결) |
| `kickboard_robot` | **로봇의 두뇌.** 요청 접수부터 대기열, 미션 판단, 주행, 도킹, 배터리까지 로봇이 실제로 생각하고 움직이는 코드. 직접 구현한 rclpy 노드와 ROS 무관 가공 로직(`*_logic.py`) |
| `kickboard_sim` | **가상 세계.** 로봇이 돌아다닐 캠퍼스, 킥보드·로봇·스테이션 모델, 테스트 상황(시나리오)과 이를 한 번에 띄우는 launch 가 들어 있다. world · 모델 · 맵 · 시나리오 · launch · 생성 스크립트 |

## 노드 연결

실선은 토픽, 굵은 민트선은 액션, 점선은 서비스입니다. 주황 점선 상자는 시뮬레이션 전용 노드입니다.

## 노드 목록

| 노드 | 쉽게 말하면 | 기능 |
| --- | --- | --- |
| `request_gateway` | **접수 창구.** 들어온 수거 요청이 말이 되는지 확인하고, 위경도를 지도 좌표로 바꿔 대기열에 넘깁니다. | 요청 검증, 위경도 → map 좌표, 순번 응답 |
| `queue_manager` | **번호표 담당.** 기다리는 킥보드 목록을 관리하며 다음에 누구를 처리할지 점수로 정합니다. | 대기열 · 점수식(거리 = 주행 경로 길이) · 병합 · 취소 · 자동 취소 · SetConfig · RViz 마커 |
| `mission_manager` | **현장 반장.** 지금 수거할지, 내려놓을지, 충전하러 갈지 결정하고 다른 노드에 일을 시킵니다. | 상태 머신, 대상 선택, 하역지 결정, `/robot_status`, `/admin_alerts`. 캠퍼스 맵에서는 `mission_manager_campus` 판이 같은 이름으로 뜸 |
| `collector` | **수거 담당.** 킥보드까지 가서 맞는지 확인하고, 뒤를 맞춰 대고 싣는 과정을 맡습니다. | CollectScooter: 이동 → 확인(3점 회전 탐색) → 후진 도킹 → 적재 |
| `battery_manager` | **배터리 계기판.** 움직인 거리와 시간만큼 로봇 배터리를 깎고, 충전 중이면 올립니다. 진짜 배터리는 없습니다. | 가상 배터리 (거리 × k1 + 시간 × k2) |
| `nav_bridge` | **운전기사.** 목적지를 받으면 길을 짜고, 장애물을 피해 바퀴를 움직입니다. | GoToPose ↔ 자체 주행(Hybrid A\* + Reeds-Shepp, 노면 비용) 또는 Nav2 |
| `dock_controller` | **주차 담당.** 충전 차고에 로봇을 정확히 넣습니다. | DockToCharger: 충전소 접근 → 도킹 |
| `sim_lidar` 시뮬 | **가짜 라이다.** 지도와 킥보드 위치를 알고서, 라이다가 봤을 법한 거리 값을 만들어 줍니다. | 지도 + 킥보드 정답 위치로 360빔 `/scan` 생성 |
| `apriltag_adapter` | **통역사.** 진짜 카메라로 태그를 읽을 때, 그 결과를 이 시스템이 알아듣는 형식으로 바꿉니다. | `perception:=apriltag` 일 때 검출 결과를 `/tag_detections` 로 변환 |
| `sim_localizer` 시뮬 | **가짜 위치 추정.** 시뮬레이터가 아는 정답 위치로 "로봇이 지금 어디 있는지"를 바로잡습니다. | 정답 위치로 map → odom 보정 |
| `scooter_fleet_sim` 시뮬 | **킥보드 연기자.** 킥보드들의 상태 보고와 넘어짐·대여·신고 같은 상황을 대신 만들어 냅니다. | 시나리오 재생, 킥보드 상태·GPS 노이즈, 이벤트 |
| `sim_tag_detector` 시뮬 | **가짜 카메라 눈.** 로봇 시야에 들어올 만한 태그만 골라 "봤다"고 알려 줍니다. | 카메라 FOV 62.2° · 3 m 안의 AprilTag 검출 흉내 |
| `arm_loader` 시뮬 | **로봇팔 연기자.** 킥보드를 싣고 내리는 팔·램프 동작을 화면에서 재생합니다. | 로봇팔 적재·하역 애니메이션 (Load/UnloadScooter): 뒤 램프 적재·하차, 앞 램프 거치대 하차 |
| `status_panel` 시뮬 | **화면 속 현황판.** Gazebo 창에서 로봇과 킥보드 상태를 한눈에 보여 줍니다. | Gazebo "Kickboard status" 패널 |
| `ops_monitor` | **기록 담당 해설자.** 로봇이 지금 무엇을 왜 하는지 정리해 알리고, 실행 기록을 남깁니다. | 운영 상황 문장 `/ops_status`, 실행 기록 JSONL, 마커 |
| `fake_base` 시뮬 | **가짜 바퀴.** Gazebo 없이도 속도 명령대로 로봇이 움직인 것처럼 위치를 계산합니다. | Gazebo 없는 kinematic 베이스 (`sim:=kinematic`) |

**왜 이렇게 했나**

로봇 코드(`kickboard_robot` 의 비시뮬 노드)는 센서·구동기를 토픽으로만 봅니다. 시뮬 전용 노드(라이다·태그·위치 추정·팔·킥보드)를 실제 드라이버로 바꾸면 같은 로봇 코드가 그대로 돌아가도록, 시뮬레이션 부분을 따로 떼어 두었습니다. 같은 이유로 Gazebo 와 가벼운 kinematic 모드가 같은 노드를 씁니다.

## 좌표계

| 좌표 | 뜻 |
| --- | --- |
| 위경도 (GPS) | 킥보드 보고와 사용자 신고가 쓰는 좌표. GPS 오차(특히 신고)가 있어 현장에서 태그로 다시 확인합니다. |
| `map` | 모든 계획·대기열 거리 계산의 기준. 맵 설정의 `gps_origin` 을 원점으로 한 동·북·위(ENU) 미터 좌표이며, `request_gateway` 가 `geo.py` (WGS84 → ECEF → ENU) 로 바꿉니다. |
| `odom` → `base_footprint` | 바퀴 오도메트리로 본 로봇 위치. 시간이 지나면 밀리므로 `sim_localizer` 가 `map → odom` 을 보정합니다 (시뮬에서는 정답 위치 사용). |
| `rear_axle` | `base_footprint` 뒤 0.62 m 의 뒷바퀴 축. 자동차식 계획·추종의 기준점 ([주행과 경로 계획](#/navigation)). |

로봇, 킥보드, 충전소의 부품과 맡는 노드는 [하드웨어 구성](#/hardware) 에 있습니다.

# 하드웨어 구성

SCOOTOVER v19, 킥보드, 두 충전소의 부품과 기능, 맡는 ROS 2 노드를 정리했습니다.

아래 사진은 Blender 설계 모델(SCOOTOVER v19, G30 킥보드, 킥스팟 4구, 로봇 차고)을 렌더한 것입니다. 부품 사진은 설명하는 부품만 주황색(일부는 원래 색)으로 두고 나머지는 흐리게 처리했습니다.

**ROS 2 노드 표시 읽는 법**

그 부품의 데이터나 동작을 맡는 노드를 적었습니다. **전용 노드 없음**은 부품을 따로 제어하거나 읽는 노드가 [노드 목록](#/architecture/nodes)에 없다는 뜻입니다. 노드는 시뮬레이션 기준이며, 실제 구동기 드라이버가 아닙니다.

## SCOOTOVER v19 외관

![전면 대각선 — 빈 적재 상태(수송 자세)](img/hw/robot_front_diag.jpg)

전면 대각선 — 빈 적재 상태(수송 자세)

![로봇팔 집게가 킥보드 발판을 잡는 장면](img/arm_grip.jpg)

SCOOTOVER v19 — 뒤쪽 경사로와 로봇팔. 적재 레인 2개(capacity 2), 로봇은 킥보드 앞 2.07 m 에 같은 방향으로 서서 후진 진입합니다.

## 로봇 부품과 장치

![구동 바퀴 4개](img/hw/part_wheels.jpg)

**구동 바퀴 4개**

로봇을 움직입니다. 반지름 0.125 m. 앞바퀴 옆마찰 0.1, 뒤 1.0 으로 줘서 뒷바퀴 축을 중심으로 돕니다 (자동차처럼).

ROS 2`nav_bridge` · `dock_controller` · `collector` · `mission_manager`(도크 후진) · `arm_loader`(하차 끝 후진) 가 `/cmd_vel` 발행. `battery_manager` 는 `/odom` 으로 이동 거리 계산. kinematic 모드의 베이스는 `fake_base`

![적재함과 레인 2개](img/hw/part_bay.jpg)

**적재함과 레인 2개**

킥보드 2대를 나란히 싣는 바닥과 안내 레일입니다.

ROS 2`mission_manager` — `capacity` 2, `/robot_status.load_count`

![뒤 램프 (2단 접이)](img/hw/part_rear_ramp.jpg)

**뒤 램프 (2단 접이)**

적재와 일반 주차구역 하차 때 펴서 킥보드가 오르내릴 경사를 만듭니다.

ROS 2전용 노드 없음 — 적재·하역 전체를 `arm_loader` 액션 하나로 흉내

![앞 램프 (레인별 2단 접이)](img/hw/part_front_ramp.jpg)

**앞 램프 (레인별 2단 접이)**

충전 거치대에 하차할 때 펴서 킥보드를 앞쪽 거치대로 밀어 꽂습니다.

ROS 2전용 노드 없음 — 적재·하역 전체를 `arm_loader` 액션 하나로 흉내

![지지대 (좌우)](img/hw/part_outrigger.jpg)

**지지대 (좌우)**

적재·하차 중 차체를 받쳐 옆으로 기울지 않게 합니다.

ROS 2전용 노드 없음 — 적재·하역 전체를 `arm_loader` 액션 하나로 흉내

![바퀴 셔틀과 게이트](img/hw/part_shuttle.jpg)

**바퀴 셔틀과 게이트**

레인마다 앞바퀴를 받아 거치 위치까지 끌고, 게이트로 바퀴를 잡습니다. 위에서 본 모습입니다.

ROS 2전용 노드 없음 — 적재·하역 전체를 `arm_loader` 액션 하나로 흉내

![로봇팔과 팔 레일 (7축)](img/hw/part_arm.jpg)

**로봇팔과 팔 레일 (7축)**

가운데 레일을 따라 앞뒤로(적재 x −0.80 m ↔ 하차 +0.79 m) 움직이며 킥보드 스템을 잡아 옮깁니다. 도달 거리 1.15 m.

ROS 2`arm_loader` 시뮬 — `/arm_loader/load` · `/arm_loader/unload`

![집게 손](img/hw/part_gripper.jpg)

**집게 손**

ㄱ자 손가락 2개가 스템을 앞뒤에서 감싸 잡습니다.

ROS 2`arm_loader` 시뮬 — `/arm_loader/load` · `/arm_loader/unload`

![스템 집게 (위·아래 2쌍)](img/hw/part_stem_clamp.jpg)

**스템 집게 (위·아래 2쌍)**

실린 킥보드의 스템을 옆에서 물어 주행 중에 세워 둡니다. 하차 때는 V자로 열고 패널 안으로 8.5 cm 들어갑니다.

ROS 2전용 노드 없음 — 적재·하역 전체를 `arm_loader` 액션 하나로 흉내

![라이다와 마스트](img/hw/part_lidar.jpg)

**라이다와 마스트**

오른쪽 앞 모서리 높이 약 1.08 m에서 주변 장애물을 봅니다.

ROS 2`sim_lidar` 시뮬 가 `/scan` 발행 → `nav_bridge`. 시뮬 라이다는 차체에 가리지 않아 뒤도 봅니다. 후방 센서 추가(v20)는 계획만 있고 아직 반영하지 않았습니다.

![전방 카메라](img/hw/part_cam_front.jpg)

**전방 카메라**

AprilTag 로 킥보드 실물·위치를 확인하고 도킹을 정렬합니다.

ROS 2`sim_tag_detector` 또는 `apriltag_adapter` → `/tag_detections` → `collector` · `dock_controller`

## 킥보드 (G30)

![수거 대상 킥보드](img/hw/scooter_full.jpg)

수거 대상 킥보드

![앞·뒤 바퀴](img/hw/scooter_wheels.jpg)

**앞·뒤 바퀴**

반지름 0.127 m, 축간 거리 0.84 m. 적재 때 앞바퀴가 셔틀에 올라갑니다.

ROS 2`scooter_fleet_sim` — 고장 코드 `tire`

![스템 (조향 기둥)](img/hw/scooter_stem.jpg)

**스템 (조향 기둥)**

뒤로 14° 기운 지름 45 mm 기둥. 로봇팔, 스템 집게, 거치대가 모두 여기를 잡습니다.

ROS 2`scooter_fleet_sim` — 고장 코드 `stem`

![핸들부](img/hw/scooter_handle.jpg)

**핸들부**

손잡이, 브레이크 레버, 계기판, 전조등이 있습니다.

ROS 2`scooter_fleet_sim` — 고장 코드 `brake` · `throttle` · `display`

![발판 (데크)](img/hw/scooter_deck.jpg)

**발판 (데크)**

0.51 × 0.17 m, 지상고 82 mm.

ROS 2`scooter_fleet_sim` — `/scooter_states` 의 `battery_pct` · `fault`

![충전 수신 패드](img/hw/scooter_pad.jpg)

**충전 수신 패드**

스템 앞면에 있고, 거치대 송신 패드와 마주 보며 충전합니다.

ROS 2전용 노드 없음 — 배터리 값은 `scooter_fleet_sim`, 충전 구역 선택은 `mission_manager`

![킥스탠드](img/hw/scooter_stand.jpg)

**킥스탠드**

혼자 설 때 받치며, 운용 중에는 편 상태로 둡니다.

ROS 2전용 노드 없음 — 넘어짐은 `tilt_deg` > 45° 로 판정

## 킥보드 충전소 (킥스팟 4구)

사진은 4구 설계 모델입니다. 시뮬레이션 맵에서는 **충전 주차구역 5곳**에 4구 2대씩(8칸)을 놓습니다. **일반 주차구역 31곳**은 거치대 없이 바닥 칸(일반 8 + 고장 분류 2)입니다.

![킥보드 3대가 꽂힌 상태, 4번 슬롯은 비어 있음](img/hw/kickspot_full.jpg)

킥보드 3대가 꽂힌 상태, 4번 슬롯은 비어 있음

![거치 기둥 4개](img/hw/ks_post.jpg)

**거치 기둥 4개**

폭 26 cm, 높이 1.15 m. 꽂힌 스템과 나란하게 약 18° 기울었습니다.

ROS 2`mission_manager` 가 빈 슬롯 선택, `scooter_fleet_sim` 가 `/zone_occupancy` 발행

![U자 거치대](img/hw/ks_holder.jpg)

**U자 거치대**

스템을 양옆에서 감싸고 앞쪽 고무 스토퍼로 받칩니다.

ROS 2`scooter_fleet_sim` — `in_parking_zone` (바르게 꽂힘)

![충전 채널과 송신 패드](img/hw/ks_charger.jpg)

**충전 채널과 송신 패드**

수신 패드와 2 mm 간격으로 마주 보며, 위에 충전 표시등이 있습니다.

ROS 2전용 노드 없음

## 로봇 스테이션 (도크)

![셔터 닫힘](img/hw/station_closed.jpg)

셔터 닫힘

![셔터 열림, 로봇 주차](img/hw/station_open.jpg)

셔터 열림, 로봇 주차

![진입 경사](img/hw/st_ramp.jpg)

**진입 경사**

안쪽 바닥(0.10 m)까지 오르는 0.45 m 체커판 경사입니다.

ROS 2`dock_controller` — `/dock_to_charger` 로 진입

![충전기와 접점판](img/hw/st_charger.jpg)

**충전기와 접점판**

뒷벽에서 로봇 앞면이 닿아 충전합니다. 접점 높이 0.30\~0.36 m. 로봇 쪽 접점은 아직 모델에 없습니다.

ROS 2`mission_manager` 의 `CHARGING` 상태, `battery_manager` 가 `/battery_pct` 발행

![AR 마커판](img/hw/st_marker.jpg)

**AR 마커판**

뒷벽의 마커 4개로 도킹 자세를 맞춥니다.

ROS 2`sim_tag_detector` → `/tag_detections` → `dock_controller` (`precise` 모드)

**모델은 생성물입니다**

로봇 · 스테이션 · 거치대 모델은 Blender 내보내기 → `build_blender_models.py` 로 만듭니다. `model.sdf` 를 손으로 고치지 말고 생성기를 고치세요.

# 미션 상태 머신

`mission_manager` 는 11개 상태를 오가며 수거 · 하역 · 충전을 결정합니다. 상태는 `/robot_status.state` 로 나갑니다.

## 상태 설명

| 상태 | 뜻 |
| --- | --- |
| `IDLE` | 도크에서 대기. 시작 시 배터리 계수를 받은 뒤 선택으로 넘어감 |
| `SELECTING` | `/queue/select_next` 로 다음 대상 결정. 하역 · 복귀 판단도 여기서만 (비선점) |
| `NAVIGATING` | CollectScooter 의 접근 단계 (킥보드 GPS 점 근처까지) |
| `VERIFYING` | 카메라로 태그 확인. 안 보이면 전·후진 원호로 좌우 ±40°, ±75° 를 둘러봄 (시간 한도 60 s) |
| `LOADING` | 적재 자리로 후진 도킹한 뒤 로봇팔 적재 |
| `DROPPING` | 목적지 구역에서 칸마다 멈춰 하역 (일반 칸은 뒤로, 충전 거치대는 앞으로) |
| `RETURNING` · `DOCKING` | 도크로 복귀, `/dock_to_charger` 로 진입 |
| `CHARGING` | `charge_target_pct`(80%) 까지 충전 |
| `FAILED` | 대상 실패 처리 후 다음 선택으로. 이동 실패한 대상은 대기열에서 `NEEDS_HUMAN` + 관리자 알림 |
| `NEEDS_HUMAN` | 도킹 반복 실패 등: 정지 후 관리자 처리 대기 |

대상이 이미 칸에 바르게 서 있으면(오신고 등) 가지 않고 `DONE` 으로 닫고, 수거 중 요청 사유가 사라지면 `CANCELLED` 로 닫습니다.

**왜 이렇게 했나**

판단(다음 대상 · 하역 · 복귀)을 `SELECTING` 한 곳에서만 하는 **비선점** 방식입니다. 수거 도중 더 급한 요청이 와도 대상을 바꾸지 않습니다. 바꾸면 이미 달린 거리가 버려지고, 점수가 비슷한 요청 사이를 오가며 아무것도 못 끝낼 수 있기 때문입니다. 대신 급한 요청은 지금 하던 수거 하나가 끝날 때까지만 기다립니다.

## 수거 단계 (CollectScooter)

1. **NAVIGATING** — `approach_standoff` 1.8 m 떨어진 접근 지점으로 이동. 이동 중 태그가 가까이 보이면 거기서 멈춤
2. **VERIFYING** — 태그로 실물 확인. 안 보이면 3점 회전으로 둘러보고, 캠퍼스 맵은 신고 위치 둘레 10.5 m 까지 확장 탐색
3. **ALIGNING** — 태그 면 ID 로 킥보드 방향을 알아내, 같은 방향으로 킥보드 앞 2.07 m 를 적재 자리로 정함. 그 앞 대기점(3.5 → 2.0 m 중 빈 곳)에서 직선 후진으로 들어가며 오차를 보정하고, 어긋나면 앞으로 뺐다가 다시 (`dock_tries` 3회, `align_spot_mode: dock`)
4. **LOADING** — 적재 직전에 앞뒤 5 cm · 옆 8 cm · 방향 3° 안으로 다시 맞춘 뒤 `/arm_loader/load` 호출

**왜 이렇게 했나**

킥보드 위치는 GPS 라 수 m 틀릴 수 있어서, 가까이 간 뒤 카메라로 실물과 정확한 위치를 다시 잡습니다(VERIFYING). 적재는 뒤 램프로 하므로 로봇이 킥보드와 **같은 방향**으로 서서 후진해 들어가야 하고, 그래서 태그로 킥보드의 방향까지 알아야 합니다(ALIGNING).

## 배터리 판단

로봇 배터리는 실제 센서가 아니라 `battery_manager` 의 계산값입니다.

소모(%) = 이동 거리(m) × k1 + 경과 시간(s) × k2

- 소모는 움직이는 상태에서만 셉니다. `IDLE` · `NEEDS_HUMAN` 은 변화 없음, `CHARGING` 에서만 충전. 계수는 맵마다 다릅니다 (기본 1.0 / 0.02, 경북대 0.02 / 0.01).
- **복귀**: 배터리 ≤ `return_battery_pct`(20%) 이면 `SELECTING` 에서 복귀를 정합니다. 충전은 `charge_target_pct`(80%) 까지 (예측상 더 필요하면 그만큼).
- **다녀올 수 있나** (`energy_check`): 대상을 고른 뒤 "가서 싣고 → 가장 가까운 충전소까지 가도 5% 가 남는가" 를 예측합니다. 모자라면 요청을 대기열에 돌려놓고(`REQUEUE`) 필요한 만큼 충전하고, 가득 충전해도 안 되면 `NEEDS_HUMAN` 으로 넘깁니다.
- **가는 도중**: 접근·확인 중에도 "지금 바로 충전소로 가야 5% 를 지킬 수 있나" 를 계속 확인하고, 그렇다면 수거를 멈추고 복귀합니다.
- 캠퍼스 판(`mission_manager_campus`)은 대상 선택을 따로 구현해 **고를 때의 예측**은 하지 않고 20% 기준으로 판단합니다. 가는 도중의 확인은 기본판과 같습니다.

**로봇 배터리와 킥보드 배터리**

둘 다 기준이 20% 지만 다른 값입니다. 로봇 배터리는 **복귀**를, 킥보드 배터리(`/scooter_states`)는 **요청 사유(LOW_BATTERY)와 하역 목적지(충전 구역)**를 정합니다.

# 대기열과 우선순위

모든 요청은 점수가 가장 높은 것부터 처리됩니다. 사유 · 대기 시간 · 거리를 한 식으로 묶습니다.

## 점수식

score = w_r · R(사유) + w_t · 대기(s) − w_d · 거리(m)

**거리(m)** 는 지도와 도로·보행로 정보가 있으면 실제 주행 경로 길이이고, 없으면 직선거리입니다 (방향·회전 반경은 반영하지 않음). 점수는 `SelectNextTarget` 이 호출될 때(로봇이 `SELECTING` 일 때) 로봇 위치 기준으로 다시 계산됩니다. 수거 중에는 대상을 바꾸지 않습니다(비선점).

| 맵 | w_r | w_t | w_d | d_max | t_max |
| --- | --- | --- | --- | --- | --- |
| 경북대 캠퍼스 (`knu_*`) | **100** | **0.5** | **1** | 1200 m | 3000 s |
| 교실 맵 (기본값) | 10 | 1 | 5 | 12.8 m | 94 s |

캠퍼스 맵은 `w_d = 1` 이라 점수 1점 = 1 m 로 읽힙니다. 사유 가중치 1 차이 = 100 m, 대기 1분 = 30 m 입니다.

**왜 이렇게 했나**

사유 순서대로만 처리하면 멀리 있는 급한 요청 하나 때문에 가까운 요청들이 계속 밀리고, 거리만 보면 먼 곳의 요청이 영영 선택되지 않습니다. 세 값을 한 점수로 묶고 대기 시간이 점수를 계속 올리게 해서(aging) 급한 것을 먼저 하되 오래 기다린 요청도 결국 선택되게 했습니다. 거리를 직선이 아닌 주행 경로 길이로 재는 것은 건물 하나를 사이에 둔 "가까운" 요청이 실제로는 멀기 때문입니다.

## 요청 사유

| 사유 | 코드 | R | 출처 |
| --- | --- | --- | --- |
| 통행 방해 신고 `OBSTRUCTION` | 5 | 4.0 | 사용자 신고 |
| 넘어짐 `FALLEN` | 1 | 3.0 | 펌웨어: 기울기 > 45° |
| 고장 `BROKEN` | 4 | 2.5 | 펌웨어 자가진단 |
| 불법 주차 `OUT_OF_ZONE` | 2 | 2.0 | 펌웨어: 구역 밖 |
| 신고 접수 `REPORTED` | 6 | 2.0 | 사용자 신고 |
| 정렬 불량 `MISALIGNED` | 7 | 1.5 | 주차 칸 6 m 안, 칸 밖 |
| 배터리 부족 `LOW_BATTERY` | 3 | 1.0 | 펌웨어: \< 20% |

**경계값**

정확히 45° · 20% 는 정상으로 봅니다. 자동 취소는 대기 중 항목이 반대 조건(≤ 45°, 구역 안, ≥ 20%, 고장 없음)을 모두 만족할 때, 또는 킥보드 보고가 8초 넘게 끊길 때입니다. 처리 중인 항목은 대기열에서 취소하지 않습니다.

## 기아 방지 상한 t_max

t_max = (w_r · ΔR_max + w_d · d_max) / w_t

보장하는 것은 **"1번보다 t_max 이상 늦게 들어온 요청은 1번을 앞지르지 못한다"** 입니다. 먼저 들어왔거나 t_max 안에 들어온 요청에는 밀릴 수 있으므로 "t_max 안에 반드시 선택된다"는 보장이 아닙니다.

## 같은 킥보드 요청 병합

- 펌웨어 판정끼리는 최신 상태를 따릅니다 (구역 밖 → 넘어짐, 다시 세워지면 배터리 부족으로 내려감).
- 사용자 신고가 끼면 가중치가 높은 사유를 남깁니다.
- 신고 위치는 GPS 오차가 커서 이미 들어온 요청의 위치를 덮지 않습니다.
- 처리 중인 항목은 병합돼도 위치를 바꾸지 않습니다.

## 요청의 상태

```
WAITING ──select_next──▶ IN_PROGRESS ──▶ DONE · FAILED · NEEDS_HUMAN · CANCELLED
   ▲                          │
   └────────── REQUEUE ───────┘   # 배터리 부족 예측 등. 접수 시각은 그대로 → 대기 점수가 이어짐
```

- `queue_manager` 는 `WAITING` 중 점수 최고 하나를 `IN_PROGRESS` 로 바꿔 넘기고, 결과는 `mission_manager` 가 `/queue/update_status` 로 알려 줍니다.
- 대상이 이미 칸에 바르게 서 있으면 `DONE`, 수거 중 요청 사유가 사라지면 `CANCELLED`.
- 재접수(REQUEUE)·병합 때 `t_enqueued` 를 유지하므로 오래 기다린 요청이 다시 맨 뒤로 가지 않습니다.

# 킥보드 목적지 분류 정책

로봇이 실어 온 킥보드를 어디에 내려놓을지 정하는 규칙입니다. 킥보드마다 상태를 보고 목적지를 따로 정합니다.

## 목적지 분류 순서

킥보드 한 대마다 아래 조건을 **위에서부터 차례로** 확인하고, 처음 맞는 조건으로 목적지를 정합니다.

1. **고장 난 킥보드** → 일반 주차구역의 **고장 분류 칸** (구역마다 바닥 칸 2개)\
   다른 킥보드와 **반대 방향**으로 세워서, 관리자가 고장 난 킥보드를 한눈에 구분할 수 있게 합니다. 배터리가 부족해도 충전 구역에는 보내지 않습니다. 어차피 수리가 먼저라 충전 칸만 차지하기 때문입니다.
2. **고장은 아니지만 배터리가 20% 미만인 킥보드** → **충전 주차구역**의 스탠드에 꽂아 충전합니다.
3. **그 외 정상 킥보드** → **일반 주차구역**의 빈 칸에 바르게 세웁니다.

목적지 종류가 정해지면, 그 종류의 구역 중 **빈칸이 남아 있는 가장 가까운 곳**으로 갑니다.

로봇 적재함에는 킥보드가 들어가는 레인이 2개 있습니다. 내릴 때는 두 대를 한꺼번에 내리지 않고 **칸 하나에 한 대씩** 내립니다. 이때 로봇은 내릴 킥보드가 실린 레인이 목표 칸과 일직선이 되도록 옆으로 살짝 비켜 섭니다. 그래야 로봇팔이 킥보드를 꺼내 그 칸에 바로 세울 수 있습니다. 목적지에 따라 로봇이 서는 자리와 내리는 방법은 아래와 같습니다.

| 목적지 | 로봇이 서는 자리 | 내리는 방법 |
| --- | --- | --- |
| 일반 칸 · 고장 분류 칸 · 충전 대기 | 킥보드를 세울 방향과 같은 방향으로 칸 앞 2.07 m | 뒤 램프 |
| 충전 거치대 | 거치대를 마주 보고 칸 앞 1.6 m | 앞 램프로 밀어 꽂음 |

## 칸이 모자랄 때

| 상황 | 동작 | 시나리오 |
| --- | --- | --- |
| 가까운 충전 구역 만석 | 다음으로 가까운 빈 충전 구역 | k13 |
| 캠퍼스 전체 충전 칸 포화 | 일반 슬롯에 세우고 "충전 대기" 표시 + 관리자 알림 | k14 |
| 가까운 일반 구역 만석 | 다음 구역으로 | k18 |
| 고장 분류 칸 부족 | 다른 구역의 고장 칸 | k19 |
| 충전 스탠드 고장 | 그 칸은 제외 | k22 |
| 구역 일시 폐쇄 | 목적지 후보에서 뺌 | k23 |

## 하역을 시작하는 때 (캠퍼스 맵)

- 적재함이 가득 찼을 때, 또는 대기열이 비었는데 실은 킥보드가 있을 때 하역합니다.
- 배터리가 20% 이하면 먼저 도크로 가서 충전하고, 실은 킥보드는 충전 뒤에 내립니다.
- 로봇 고장(k29)이 나면 수거를 멈추고 도크로 돌아가며, 남은 요청은 대기열에 보류합니다.

# 주행과 경로 계획

로봇은 자동차처럼 움직입니다. 제자리에서 돌 수 없고, 뒷바퀴 축을 중심으로 돌며, 평소에는 인도로 다닙니다.

## 자동차식 제약

- 최소 회전 반경 R = 1.8 m (축거 1.24 m, 조향각 35° 가정). `|w| ≤ |v| / R` 이므로 서 있으면 회전 0
- 주행·수거·도킹·도크 후진의 속도 명령은 `motion.car_limit` 를 거칩니다
- 방향을 크게 바꿀 때는 전·후진을 섞는 3점 회전
- 계획·추종·후진 도킹의 기준점은 뒤축(`rear_axle`, `base_footprint` 뒤 0.62 m). `GoToPose` 와 다른 노드의 pose 는 `base_footprint` 그대로

**왜 이렇게 했나**

로봇 모델은 앞바퀴 옆마찰을 낮춰 뒷바퀴 축을 중심으로 도는 차량형입니다. 제자리 회전을 허용하면 시뮬에서는 쉬워도 실제 차체로는 따라갈 수 없는 경로가 나오므로, 계획 단계부터 회전 반경을 지키게 했습니다.

## 계획

- (x, y, 방향) 공간의 **Hybrid A\***, 도착 자세는 **Reeds-Shepp 곡선**으로 맞춤 (`kinematic_planner.py`, `reeds_shepp.py`)
- 여유를 두어 계획 반경은 R × 1.1 = 1.98 m
- 후보 중 길이 · 후진(1.8배) · 전후진 전환(2 m 환산) 비용이 가장 낮은 경로를 선택

격자 A\* 는 칸 사이를 꺾어 가는 경로를 내서 회전 반경을 지킬 수 없습니다. Hybrid A\* 는 방향까지 상태로 두고 실제로 갈 수 있는 원호로만 뻗어 나가므로 결과를 그대로 따라갈 수 있고, 마지막에 Reeds-Shepp 곡선으로 도착 자세(적재 · 하역 방향)까지 정확히 맞춥니다.

## 인도 우선 (노면 비용)

| 노면 | 1 m 당 비용 배수 |
| --- | --- |
| 보행로 · 횡단보도 | 1.0 |
| 차도 바깥 길가 (2.5 m) | 1.25 |
| 그 밖의 빈 땅 | 2.0 |
| 차도 | 8.0 |

차도는 횡단보도로 건너고, 차도 위의 킥보드처럼 목표가 차도에 있을 때만 그 근처에서 나갑니다. 차도를 금지가 아닌 **비싼 길**로 둔 것은, 차도에 넘어진 킥보드도 치워야 하고 금지하면 갈 길이 아예 없어지는 곳이 생기기 때문입니다. 곡선 계획에서는 배수를 최대 3 으로 낮춰 씁니다 (차도 모서리를 스칠 수밖에 없는 곳에서 탐색이 끝나지 않는 문제).

## 충돌 검사

차체를 원 3개로 덮어 경로 위 모든 자세(0.1 m 간격)를 정적 지도 + 라이다 장애물과 검사합니다. 진입 금지 구역은 벽이 아니라서, 구동축 중심만 경계에서 떨어지면 차체 앞부분은 나가도 됩니다.

## 코스트맵과 라이다

코스트맵 = 정적 지도 + 라이다로 본 장애물(맞은 칸은 60초 기억, 빔이 지나간 칸은 비움). 경로를 주기적으로 확인하고, 막히거나 0.6 m 넘게 벗어나면 다시 계획합니다.

**왜 sim_lidar 인가**

개발 VM(ogre1)의 Gazebo `gpu_lidar` 는 모든 빔에 0.12 m 만 내서 쓸 수 없습니다. `sim_lidar` 가 정적 지도 + 킥보드 정답 위치로 360빔을 쏴서 `/scan` 을 만듭니다. 차체에 가리지 않으므로 후진 중 뒤 장애물 판단은 실물보다 유리합니다. x86 + ogre2 PC 에서는 `gz_bridge.yaml` 에 `/scan` 을 다시 넣으면 실제 센서로 돌아갑니다.

## 안전 정지와 재시도

| 상황 | 동작 |
| --- | --- |
| 후진 중 뒤 0.25 m 안에 장애물 | 멈추고, 계속 있으면 앞으로 빠진 뒤 다시 계획 |
| 8초 동안 움직이지 못함 | 반대쪽으로 빠져나온 뒤 다시 계획 |
| 경로를 못 찾음 | `standoff` 목표는 도착 방향을 풀고, 그래도 안 되면 0.8 m 직진·후진 뒤 다시 계획 |

`nav_bridge` 는 목표당 최대 `max_retries`(2) 번 다시 시도합니다. 실패 사유는 `pose unavailable` · `scan unavailable` · `no safe approach point` · `no path` · `blocked` 등으로 GoToPose 결과 `message` 에 담습니다.

# 인식과 도킹

킥보드 확인과 도킹은 AprilTag 검출 결과(`/tag_detections`)를 씁니다.

## AprilTag 검출

| 모드 | 동작 |
| --- | --- |
| `perception:=sim` 기본·발표 | `sim_tag_detector` 가 정답 위치 + 카메라 FOV 62.2° · 최대 3 m · 노이즈로 검출을 흉내. 카메라 렌더링 생략 |
| `perception:=apriltag` | 실제 카메라 영상 + `apriltag_ros` → `apriltag_adapter`. 향후 확장용 |

킥보드 방향은 면마다 다른 태그 ID(`base + 150 × face`)로 알아냅니다. 어느 면이 보였는지로 킥보드가 어느 쪽을 보고 있는지 알 수 있어서, 후진 적재 자리를 정할 수 있습니다. 지표 수치는 "시뮬레이션 검출 기준"으로 표기합니다.

## 도킹 모드

| `dock_mode` | 동작 | 쓰임 |
| --- | --- | --- |
| `snap` (기본) | 충전소 앞까지 주행 → 도킹 자리로 들어간 뒤 시뮬레이터에서 자리 맞춤 (Gazebo `set_pose` / kinematic `/sim/set_robot_pose`). 항상 성공 | 시나리오 실행 |
| `precise` | pre-dock → 태그로 목표를 보정하며 도킹 직선을 따라 진입 (제자리 회전 없음, 어긋나면 뺐다가 다시) | 정밀 도킹 시연 · 도킹 오차 측정 |

**왜 이렇게 했나**

시나리오의 목적은 요청 → 수거 → 하역 → 충전의 운영 흐름을 보는 것입니다. `snap` 은 충전소 앞 이동이 실패해도 도킹 자리로 옮겨 성공 처리하므로, 도킹 실패 때문에 미션 전체가 멈추지 않습니다. 도킹 자체의 성능은 `precise` 로 따로 봅니다.

**지표 주의**

snap 모드의 도킹 오차(거의 0)는 시뮬레이터가 맞춘 값입니다. 도킹 성능 지표는 `precise` 로 측정하세요 (목표 ≤ 5 cm, ≤ 5°).

# 통신부와 가공부

노드 연결은 단순하게 고정하고, 노드 안의 계산은 ROS 를 모르는 파이썬 모듈로 분리합니다.

```
구독 / 서비스 요청 / 액션 목표        # 통신부: <노드>.py
      │  ROS 메시지 → 파이썬 값
      ▼
가공 함수·클래스                       # 가공부: <영역>_logic.py, planner.py ...
      │  rclpy 를 import 하지 않음 → 단위 테스트·벤치마크가 바로 된다
      ▼
발행 / 서비스 응답 / 액션 결과          # 통신부
```

## 규칙

- 가공부는 `rclpy` · 메시지 타입을 import 하지 않습니다 (numpy · scipy · yaml 은 가능).
- 통신부는 메시지 변환, 파라미터, 타이밍, 로그만 맡습니다.
- 토픽 이름 · 메시지 · 노드 이름 변경은 "통신부 변경"이라 팀에 미리 알립니다.

## 노드 ↔ 가공부

| 노드 | 가공부 |
| --- | --- |
| `request_gateway` | `geo`, `queue_logic` |
| `queue_manager` | `queue_book`, `queue_logic` |
| `mission_manager` | `mission_logic` (`Cargo`, `ChargerSlots`), `drop_zones` |
| `collector` | `collector_logic`, `motion` |
| `dock_controller` | `dock_logic`, `motion` |
| `nav_bridge` | `nav_logic`, `kinematic_planner`, `reeds_shepp`, `surface`, `campus_nav`, `planner`, `motion` |
| `battery_manager` | `battery_logic` |
| `sim_lidar` · `sim_tag_detector` · `sim_localizer` | `lidar_logic` · `tag_sim_logic` · `localizer_logic` |

# 튜토리얼

직접 따라 하며 시스템을 돌려 보는 실습 목차입니다.

명령을 한 단계씩 실행하면서 시나리오를 돌리고, 실행 중 로봇의 상태를 확인하고, 수동으로 요청을 넣어 보고, 끝난 뒤 결과를 분석합니다. 시작하기의 설치를 마친 뒤 아래 순서대로 진행하세요.

## 이 목차의 페이지

# 시나리오 실행하기

`run_all_knu.sh` 로 시나리오를 하나 또는 여러 개 연속으로 돌리고, 끝나면 요약과 리플레이를 받습니다.

## 하나만 돌리기

```
./run_all_knu.sh --gui --rtf 4 k04
```

시나리오 주변만 잘라 만든 작은 world 에서 4배속으로 돕니다. 로봇이 도크로 돌아와 `--grace`(200 s) 동안 새 일이 없으면 끝나고 다음 시나리오로 넘어갑니다.

## 여러 개 묶어서

발표 데모 추천 3개

```
./run_all_knu.sh --gui --rtf 4 k32 k08 k13
```

분류별

```
./run_all_knu.sh --gui --rtf 4 k01 k02 k03 k04 k05 k06 k07 k08                       # A 상태별 기본
./run_all_knu.sh --gui --rtf 4 k09 k10 k11 k12                                       # B 복합 판단
./run_all_knu.sh --gui --rtf 4 --limit 5400 k13 k14 k15 k16 k17 k18 k19              # C 수용량·적재량
./run_all_knu.sh --gui --rtf 4 k20 k21 k22 k23 k24 k25 k26 k27 k28 k29 k30 k31 k32  # D 돌발상황
./run_all_knu.sh --gui --rtf 4 --limit 5400                                           # 전부 (k00~k32)
```

## 옵션

| 옵션 | 뜻 |
| --- | --- |
| `--gui` | Gazebo 화면을 띄움 (한 번에 하나씩) |
| `--rtf 4` | 4배속. 로봇이 버벅이거나 경로를 벗어나면 3 으로 |
| `--full` | 작은 world 대신 캠퍼스 전체 world (무거움) |
| `--grace S` | 대기로 돌아온 뒤 S 초 동안 새 일이 없으면 다음으로 (기본 200) |
| `--limit S` | 시나리오당 최대 S 초 (기본 3600) |
| `--kinematic -j N` | Gazebo 없이 로직만, N 개 동시 실행 |
| `--speed X` | 로봇 최고 속도 m/s 덮어쓰기 (비우면 맵 기본 1.2). Gazebo 에서는 모터 한계 1.2 위로는 잘림 |
| `--map 이름` | 맵 덮어쓰기 (예: `knu_campus` 지형 캠퍼스) |
| `--rviz` | RViz 함께 띄움 |

## ros2 launch 로 직접

스크립트 없이 하나만 띄울 수도 있습니다. 끝나도 자동으로 꺼지지 않으니 Ctrl+C 로 끕니다.

```
ros2 launch kickboard_sim bringup.launch.py scenario:=k08 map:=local rtf:=4 start_delay:=15
```

전체 인자는 [Launch 인자](#/ref-launch) 를 보세요.

**카메라 고정**

Gazebo 카메라는 로봇을 따라갑니다. 고정 화면으로 보려면:

```
gz service -s /gui/follow --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req 'data: ""'
```

# 실행 중 상태 보기

시뮬레이션이 도는 동안 새 터미널에서 로봇이 무엇을, 왜 하고 있는지 봅니다.

1. **새 터미널에서 환경 불러오기**

   ```
   source install/setup.bash
   ```
2. **운영 상황 한 줄 요약** — 지금 하는 일 · 어디로 · 왜 · 목적지 · 정렬 결과

   ```
   ros2 topic echo /ops_status
   ```
3. **로봇 상태** — 상태 · 배터리 · 적재 수 · 현재 대상

   ```
   ros2 topic echo /robot_status
   ```

   ```
   battery_pct: 87.4
   load_count: 1
   capacity: 2
   state: NAVIGATING
   current_target_id: '3'
   ```

   출력 예시 (값은 실행마다 다름)
4. **대기열**

   ```
   ros2 topic echo /queue_status
   ros2 service call /get_queue kickboard_interfaces/srv/GetQueue
   ```
5. **거치대 점유 · 관리자 알림**

   ```
   ros2 topic echo /zone_occupancy
   ros2 topic echo /admin_alerts
   ```

## RViz 로 보기

`rviz:=true` 를 주면 킥보드 상태 색, 경로, 목적지 화살표, 구역, 대기열 마커(순위 · 대기 시간)가 함께 보입니다.

```
ros2 launch kickboard_sim bringup.launch.py scenario:=k08 map:=local rviz:=true
```

## Gazebo 패널

Gazebo 오른쪽 아래 **Kickboard status** 패널에서 **Echo** 를 누릅니다. 터미널에서는:

```
gz topic -e -t /echo
```

# 수동으로 요청 보내기

시나리오 밖에서 직접 수거 요청을 넣고, 취소하고, 설정을 바꿔 봅니다.

## 수거 요청

위경도는 서비스 지역 안이어야 합니다. 캠퍼스 맵의 map 원점은 `gps_origin` (35.8904, 128.6103) 이고 +x = 동, +y = 북입니다. `reason` 은 [사유 코드](#/queue) 입니다.

```
ros2 service call /request_collection kickboard_interfaces/srv/RequestCollection \
  "{scooter_id: '99', lat: 35.8904, lon: 128.6103, reason: 1}"
```

응답의 `accepted` · `queue_position` 으로 접수 여부와 순번을 봅니다. 거절되면 `message` 에 이유(`위경도 범위 오류`, `서비스 지역 밖 (x, y)`, `알 수 없는 reason` 등)가 담기고, 같은 킥보드 요청과 합쳐지면 `병합됨:` 으로 시작합니다.

**실물이 없는 ID**

시나리오에 없는 ID 라 로봇이 가서 회전 탐색 후 **확인 실패** 경로를 탑니다. 실물이 있는 킥보드는 시나리오 YAML 로 추가하세요.

## 취소

```
ros2 service call /cancel_request kickboard_interfaces/srv/CancelRequest "{scooter_id: '9'}"
```

## 실행 중 설정 바꾸기

음수 값은 "변경 안 함"입니다.

```
ros2 service call /set_config kickboard_interfaces/srv/SetConfig \
  "{return_battery_pct: 30.0, capacity: -1, w_r: -1.0, w_t: 2.0, w_d: -1.0}"
```

노드 파라미터는 `ros2 param set` 으로도 바꿀 수 있습니다.

```
ros2 param set /mission_manager return_battery_pct 30.0
ros2 param set /arm_loader time_scale 2.0
```

## 수동 도킹

```
ros2 action send_goal /dock_to_charger kickboard_interfaces/action/DockToCharger "{station_id: station_1}" --feedback
```

# 결과 분석과 리플레이

시나리오가 기대대로 끝났는지 확인하고, 브라우저에서 다시 재생합니다.

## 자동 (run_all_knu.sh)

스크립트로 돌리면 끝날 때 (또는 Ctrl+C 로 멈출 때) 자동으로 만들어집니다.

| 파일 | 내용 |
| --- | --- |
| `results/knu_<날짜_시각>/summary.txt` | 시나리오별 통과 / 부분 (예상 결과와 비교) |
| `results/ops_replay.html` | 시나리오별 최신 기록 리플레이 (×1 \~ ×60) |
| `~/.ros/kickboard_ops/<시나리오>_<시각>.jsonl` | 원본 실행 기록 |

## 수동

```
python3 src/kickboard_sim/scripts/check_knu_runs.py      # 시나리오별 통과/부분
python3 src/kickboard_sim/scripts/build_ops_replay.py    # 리플레이 만들기
xdg-open results/ops_replay.html
```

## PRD 지표 (rosbag)

1. **기록**

   ```
   ros2 bag record -o bags/k08 /mission_events /robot_status /queue_status
   ```
2. **분석**

   ```
   ros2 run kickboard_robot analyze bags/k08
   ```

   수거 성공률, 최대/평균 대기 시간, 도킹 위치·방향 오차, GPS 오차 vs 카메라 보정 후 오차가 나옵니다.

**측정할 때는 하나만**

VM 부하가 크면 rosbag 기록이 늦게 시작돼 앞부분 이벤트가 빠질 수 있습니다.

# How-to

특정 작업을 해야 할 때 찾아보는 방법 모음입니다.

튜토리얼처럼 처음부터 따라 하는 실습이 아니라, 시나리오를 새로 만들거나 맵을 바꾸거나 문제가 생겼을 때처럼 목적이 분명할 때 필요한 절차만 정리했습니다. 필요한 페이지만 골라 읽으면 됩니다.

## 이 목차의 페이지

# 시나리오 만들기·고치기

경북대 시나리오 YAML 은 생성 스크립트가 만듭니다. YAML 을 직접 고치지 말고 스크립트를 고칩니다.

## 다시 만들기

```
python3 src/kickboard_sim/scripts/build_knu_scenarios.py     # 시나리오 (좌표·접근·조건 검사)
python3 src/kickboard_sim/scripts/build_scenario_worlds.py   # 시나리오 전용 작은 world
python3 src/kickboard_sim/scripts/build_knu_campus.py        # 캠퍼스 맵 전체 (약 40초)
colcon build --packages-select kickboard_sim && source install/setup.bash
```

스크립트는 장소(건물 출입구, 보행로, 잔디, 슬롯)로 적힌 시나리오를 맵 좌표로 바꾸고 다음을 검사합니다: 캠퍼스 안 · 건물/물 위 아님 · 킥보드끼리 1.1 m 이상 · 도크에서 킥보드 옆까지 도달 가능 · 적재 자리의 직선 후진 공간과 대기점까지의 Reeds-Shepp 경로 · 시나리오가 노리는 조건 성립.

## YAML 형식

src/kickboard_sim/config/scenarios_knu/k04.yaml (발췌)

```
name: "K04. 넘어진 킥보드"
id: k04
category: "A 상태별 기본"
map: knu_campus_flat
situation: "바람 부는 날 인문대(104) 앞 보행로에 1대가 처음부터 넘어져 있고, 30초에 ..."
expected:     # 킥보드별 예상 처리 순서·목적지 구역
  - {id: 1, order: 1, dest: general, zone: P15, reasons: ["넘어짐", "불법 주차"]}
  - {id: 2, order: 2, dest: general, zone: P24, reasons: ["불법 주차"]}
pass_criteria:
  - "일반 주차구역 슬롯: #1,2 → 슬롯 중심 ±0.3 m, 방향 ±15°"
  - "충돌 0회, 계단·건물·운동장 진입 0회"
robot: {initial_battery_pct: 100, capacity: 2}
scooters:      # id = AprilTag id
  - {id: 1, x: 43.11, y: 72.93, yaw_deg: -21.2, tilt_deg: 90, battery_pct: 70, place: walkway, where: "인문대 앞 보행로"}
  - {id: 2, x: -262.25, y: -251.36, yaw_deg: 97.0, battery_pct: 55, place: roadside, where: "대운동장 옆 도로가"}
events:
  - {t: 30, id: 2, type: "fall"}
```

### 킥보드 필드

| 필드 | 뜻 |
| --- | --- |
| `x` `y` `yaw_deg` `tilt_deg` `battery_pct` | 위치·자세·배터리 (tilt > 45° = 넘어짐) |
| `model` | `false` 면 요청만 오고 실물 없음 (확인 실패 검증) |
| `spawn_at` | 등장 시각 (s) |
| `fault` | 고장 코드: brake · motor · throttle · lock · display · tire · stem |
| `slot` / `charging` | 처음부터 슬롯에 바르게 서 있음 / 스탠드에서 충전 중 |
| `silent` / `false_report` | 펌웨어가 요청하지 않음 (신고로만) / 오신고 |

### 이벤트

| type | 뜻 |
| --- | --- |
| `fall` · `stand` | 넘어짐 / 다시 세워짐 |
| `battery` · `move` | 배터리 변경 / 위치 이동 |
| `rent` · `return` | 누가 빌려 감 / 반납 |
| `report` | 사용자 신고 {reason, gps_error_m, note} |
| `fault` | 고장 발생 {code, detect}. `detect: on_inspect` 면 현장 확인 때 드러남 |
| `park` | 사용자가 직접 슬롯에 세움 → 자동 취소 |
| `stand_fault` · `zone_closed` | 충전 스탠드 고장 / 구역 일시 폐쇄 {zone, duration} |
| `gps_drift` | 반경 안 킥보드의 GPS 노이즈를 키움 {x, y, radius, sigma} |
| `robot_fault` | 로봇 고장 (로봇팔 등) |
| `obstacle` · `pedestrian` · `remove_obstacle` | 장애물 · 보행자 추가 / 제거 |

# 맵 바꾸기

맵에 종속된 값은 맵 설정 파일 한 곳에 모여 있습니다.

## 관련 파일

| 파일 | 내용 |
| --- | --- |
| `config/maps/<맵>.yaml` | GPS 기준점, 로봇 스폰(=도킹) pose, 충전소 태그 pose, 구역 폴리곤, `params.queue_manager` 덮어쓰기, `mission_variant` |
| `worlds/<맵>.sdf` | Gazebo world |
| `maps/<맵>.{png,yaml}`, `<맵>_lidar.*` | 주행용 지도 · 라이다용 지도 |
| `maps/knu_campus.json` | 도로 · 보행로 · 횡단보도(노면 비용), 지형 높이 |

맵 이름은 `map:=` 인자 → 시나리오 YAML 의 `map` 키 → 기본 맵 순서로 정해집니다. `map:=local` 은 그 시나리오 주변만 잘라 만든 world 입니다.

**지도 해상도 주의**

0.25 m 지도에서는 차고 문기둥 같은 얇은 구조물을 얇게 그려야 합니다. 두껍게 그리면 도크 출발이나 경로가 막힙니다.

# 문제 해결

자주 만나는 증상과 해결법입니다.

| 증상 | 원인 / 해결 |
| --- | --- |
| Gazebo 창이 안 뜨거나 바로 꺼짐 | 디스플레이 없음 또는 VM 부하. `gui:=false` 로 서버만, 또는 `sim:=kinematic` |
| `Couldn't open X display` | SSH 세션. 데스크톱 터미널에서 실행하거나 `gui:=false sensors:=false` |
| 로봇이 안 생김 | world 로드가 느림. `start_delay:=20` |
| 로봇이 경로를 벗어나거나 멈칫거림 | 배속이 너무 높음. `--rtf 3` 이하로 |
| 고친 코드가 반영 안 됨 | Python 노드는 복사 설치. `colcon build` 후 `source install/setup.bash` |
| `/scan` 이 전부 0.12 m | VM 의 gpu_lidar 문제. `sim_lidar` 를 쓰는 기본 설정 유지 |
| 대상이 `NEEDS_HUMAN` | 접근 자리 · 경로가 없음 (`no path`, `no safe approach point`). 시나리오 좌표나 지도 확인 |
| `align_failed` · `align_timeout` | 적재 자리 앞이 좁거나 막힘. 로그의 `도킹 대기점 없음` · `후진 도킹` 줄에서 원인 확인 |
| `서서 도는 명령` 경고 | 자동차식 제약을 거치지 않은 `/cmd_vel` 이 있음 (`motion.car_limit` 확인) |
| rosbag 앞부분 이벤트 누락 | VM 부하. 시뮬레이션을 하나만 돌릴 것 |

## 가볍게 돌리는 순서

1. `sim:=kinematic rviz:=true` — Gazebo 없이 로직만
2. `gui:=false rviz:=true` — Gazebo 서버만, RViz 로 보기
3. 시뮬레이션은 한 번에 하나만, 브라우저 · VS Code 는 닫기

# 레퍼런스

정확한 이름과 값을 찾아보는 사전 같은 목차입니다.

launch 인자, 토픽, 서비스, 액션, 메시지 형식, 파라미터 기본값, 시나리오 목록을 표로 정리했습니다. 처음부터 읽기보다는 명령을 짤 때나 코드를 고칠 때 필요한 항목을 찾아보는 용도입니다.

## 이 목차의 페이지

# Launch 인자

`ros2 launch kickboard_sim bringup.launch.py <인자>:=<값>`

| 인자 | 기본값 | 값 | 설명 |
| --- | --- | --- | --- |
| `scenario` | `k08` | `k00` \~ `k32` 또는 YAML 경로 | 실행할 시나리오 |
| `map` | (시나리오) | `local` · 맵 이름 | 시뮬레이션을 돌릴 맵. `local`: 시나리오 주변만 잘라 만든 가벼운 맵 `knu_campus_flat`: 경북대학교 전체 맵 비우면 기본 `map` 사용 |
| `sim` | `gz` | `gz` · `kinematic` | 시뮬레이터 종류. `gz`: Gazebo 로 눈으로 확인 `kinematic`: Gazebo 없이 로그로 확인 |
| `nav` | `simple` | `simple` · `nav2` | 직접 구현 주행 / Nav2 (설치 필요) |
| `perception` | `sim` | `sim` · `apriltag` | 검출 흉내 / 실제 카메라 |
| `gui` | `true` | bool | Gazebo GUI |
| `rviz` | `false` | bool | RViz |
| `sensors` | `true` | bool | `false`: 라이다·카메라 렌더링 끔 |
| `arm` | `true` | bool | 로봇팔 애니메이션 (`sim:=gz`) |
| `rtf` | `1.0` | float | 실시간 배율 |
| `speed` | (없음) | float | 로봇 최고 속도 m/s 덮어쓰기 (비우면 맵 기본값) |
| `follow` | `true` | bool | Gazebo 카메라가 로봇을 따라감 |
| `start_delay` | `6.0` | 초 | Gazebo 기동 후 노드 시작까지 대기 |

# 토픽

주기는 코드의 타이머·모델 설정 값입니다 (실행해서 잰 값이 아님).

| 토픽 | 타입 | 발행 | 주기 |
| --- | --- | --- | --- |
| `/scooter_states` | `ScooterState` | scooter_fleet_sim | 킥보드 1대당 1 Hz |
| `/queue_status` | `QueueStatus` | queue_manager | 1 Hz |
| `/queue_markers` | `MarkerArray` | queue_manager | 1 Hz |
| `/robot_status` | `RobotStatus` | mission_manager | 2 Hz |
| `/admin_alerts` | `AdminAlert` | mission_manager | 이벤트 |
| `/scooter_dropped` | `ScooterTruthArray` | mission_manager | 이벤트 |
| `/scooter_loaded` | `std_msgs/String` | collector | 이벤트 |
| `/mission_events` | `std_msgs/String` | 여러 노드 (common) | 이벤트 |
| `/battery_pct` · `/battery_low` | `Float32` · `Bool` | battery_manager | 2 Hz |
| `/ops_status` | `std_msgs/String` | ops_monitor | 2 Hz |
| `/ops_markers` · `/ops_map_markers` | `MarkerArray` | ops_monitor | 1 Hz · 한 번 |
| `/zone_occupancy` | `std_msgs/String` | scooter_fleet_sim | 1 Hz |
| `/sim/obstacles` · `/sim/campus_events` 시뮬 | `std_msgs/String` | scooter_fleet_sim | 상황에 따라 |
| `/sim/robot_pose` 시뮬 | `PoseStamped` | Gazebo (gz bridge) | — |
| `/tag_detections` | `TagDetectionArray` | sim_tag_detector | 10 Hz |
| `/scan` | `LaserScan` | sim_lidar | 5 Hz |
| `/cmd_vel` | `Twist` | nav_bridge · dock_controller · collector · mission_manager · arm_loader | 20 Hz (주행 중) |
| `/arm_loader/next_lane` 시뮬 | `std_msgs/Int8` | arm_loader | — |
| `/odom` | `Odometry` | Gazebo / fake_base | 30 Hz |
| `/sim/scooter_truth` 시뮬 | `ScooterTruthArray` | scooter_fleet_sim | 5 Hz |
| `/sim/set_robot_pose` 시뮬 | `PoseStamped` | dock_controller (snap) | 이벤트 |

**`/cmd_vel` 공유**

nav_bridge · dock_controller · collector · mission_manager · arm_loader가 함께 씁니다. 두 노드가 동시에 보내지 않도록 하고, 서서 도는 명령은 내지 않습니다.

# 서비스

외부 는 사용자·관리자용, 내부 는 노드 사이 전용입니다.

## `/request_collection` 외부

`RequestCollection` · 제공: request_gateway

```
uint8 FALLEN=1  OUT_OF_ZONE=2  LOW_BATTERY=3  BROKEN=4  OBSTRUCTION=5  REPORTED=6  MISALIGNED=7
string scooter_id
float64 lat
float64 lon
uint8 reason
---
bool accepted
uint32 queue_position
string message
```

## `/get_queue` 외부

`GetQueue` · 제공: queue_manager · 응답 `QueueItem[] items`

## `/cancel_request` 외부

```
string scooter_id
---
bool success
string message
```

## `/set_config` 외부

```
# 음수 값은 "변경하지 않음"
float32 return_battery_pct
int32 capacity
float32 w_r
float32 w_t
float32 w_d
---
bool success
string message
```

## 내부 서비스 내부

| 서비스 | 타입 | 호출 → 제공 | 내용 |
| --- | --- | --- | --- |
| `/queue/enqueue` | `EnqueueRequest` | request_gateway → queue_manager | map 좌표로 변환된 요청 등록, 병합 여부·순번 응답 |
| `/queue/select_next` | `SelectNextTarget` | mission_manager → queue_manager | 점수 최고 항목을 IN_PROGRESS 로 바꾸고 반환 |
| `/queue/update_status` | `UpdateRequestStatus` | mission_manager → queue_manager | DONE / FAILED / NEEDS_HUMAN / CANCELLED / REQUEUE, 보정 위치 |

# 액션

오래 걸리는 작업은 모두 액션입니다. 피드백으로 진행 단계를 볼 수 있습니다.

## `/collect_scooter`

`CollectScooter` · mission_manager → collector

```
string scooter_id
geometry_msgs/PoseStamped target_pose
---
bool success
string failure_reason
geometry_msgs/PoseStamped corrected_pose
---
string phase              # NAVIGATING / VERIFYING / ALIGNING / LOADING
float32 distance_remaining
uint8 load_count
```

## `/dock_to_charger`

`DockToCharger` · mission_manager → dock_controller

```
string station_id
---
bool success
float32 position_error_m
float32 yaw_error_deg
---
string phase              # APPROACH / ALIGN / DOCKED
float32 lateral_error
float32 yaw_error
```

## `/nav_bridge/go_to_pose` 내부

`GoToPose` · collector, dock_controller → nav_bridge. 우리 인터페이스와 주행 백엔드 사이의 경계입니다.

```
geometry_msgs/PoseStamped target_pose
float32 standoff          # >0 이면 target 에서 로봇 쪽으로 이 거리만큼 떨어진 곳이 목표
---
bool success
uint8 attempts
string message
---
float32 distance_remaining
uint8 attempt
```

## `/arm_loader/load` · `/arm_loader/unload` 시뮬

`LoadScooter` / `UnloadScooter` · `sim:=gz` 전용. 서버가 없으면 collector 는 `load_time_sec` 정지로 대신합니다.

```
# LoadScooter
string scooter_id
---
bool success
string message
uint8 slot                # 실린 칸 (0 = 맨 뒤)
---
string phase              # REACH / DESCEND / GRIP / LIFT / SWING / PLACE / RELEASE / RETRACT
float32 progress
```

```
# UnloadScooter
string scooter_id
bool remove_only          # true: 애니메이션 없이 지움 (충전 끝나 치움)
bool keep_as_cargo        # true: 충전 자리에 세우되 정상 킥보드로 되돌리지 않음
bool onto_stand           # true: 앞 램프로 충전 거치대에 꽂음 (기본: 뒤 램프로 내림)
geometry_msgs/Pose target
---
bool success
string message
geometry_msgs/Pose placed_pose
---
string phase
float32 progress
```

# 메시지

`kickboard_interfaces/msg`

## ScooterState

킥보드 펌웨어가 주기적으로 내보내는 상태.

```
string id
float64 lat
float64 lon
float32 tilt_deg
float32 battery_pct
bool in_parking_zone       # 캠퍼스: 슬롯에 바르게 서 있음 (거치대 센서)
string fault               # 고장 코드, 빈 문자열 = 정상
bool in_slot_area          # 거치대 6 m 안이지만 슬롯 밖 → 정렬 불량
builtin_interfaces/Time stamp
```

## RobotStatus

```
float32 battery_pct
uint8 load_count
uint8 capacity
string state               # 미션 상태 머신 참고
string current_target_id
```

## QueueItem · QueueStatus

```
string STATUS_WAITING=WAITING        STATUS_IN_PROGRESS=IN_PROGRESS   STATUS_DONE=DONE
string STATUS_FAILED=FAILED          STATUS_NEEDS_HUMAN=NEEDS_HUMAN   STATUS_CANCELLED=CANCELLED
string id
uint8 reason
float32 wait_sec
float32 score
string status
float64 x                  # map 좌표 (GPS 변환값, 카메라 보정 후 갱신)
float64 y
uint8 nav_failures
```

```
# QueueStatus
builtin_interfaces/Time stamp
QueueItem[] items
```

## AdminAlert

```
string id
string reason
string message
builtin_interfaces/Time stamp
```

## TagDetection · TagDetectionArray

```
# pose 는 map 프레임, 방향은 태그 면의 바깥쪽 법선(yaw)
int32 id
geometry_msgs/Pose pose
float32 distance
```

## ScooterTruthArray 시뮬

```
# 킥보드 실제 위치. 시뮬 노드·모니터·지표 계산과 /scooter_dropped 에 사용
std_msgs/Header header
string[] ids
geometry_msgs/Pose[] poses
```

# 파라미터

`src/kickboard_sim/config/robot_params.yaml`. 맵 설정의 `params` 가 일부를 덮어씁니다.

## mission_manager

| 이름 | 기본 | 설명 |
| --- | --- | --- |
| `capacity` | 2 | 적재 레인 수 (SCOOTOVER v19) |
| `return_battery_pct` | 20.0 | 이 아래면 복귀 |
| `charge_target_pct` | 80.0 | 충전 목표 |
| `scooter_battery_threshold_pct` | 20.0 | 킥보드 배터리가 이보다 낮으면 충전 구역으로 |
| `opportunistic_drop_dist` | 2.0 | 근처 하역 거리 (m), 0 = 끔. 캠퍼스 판은 쓰지 않음 |
| `drop_clearance` | 1.05 | 하역 때 서는 자리의 벽 여유 |
| `undock_distance` | 1.0 (캠퍼스 3.0) | 도크에서 출발할 때 후진 거리 |

## queue_manager

| 이름 | 기본 | 설명 |
| --- | --- | --- |
| `w_r` · `w_t` · `w_d` | 10 · 1 · 5 (캠퍼스 100 · 0.5 · 1) | 점수식 가중치 |
| `d_max` | 12.8 (캠퍼스 1200) | t_max 계산용 최대 거리 |
| `auto_cancel` | true | 정상으로 돌아오거나 보고가 끊긴 킥보드 자동 취소 |
| `stale_cancel_sec` | 8.0 | 보고가 이만큼 끊기면 취소 |
| `tilt_threshold_deg` · `battery_threshold_pct` | 45 · 20 | 요청 판정 임계값 |

## collector

| 이름 | 기본 | 설명 |
| --- | --- | --- |
| `approach_standoff` | 1.8 | 로봇 중심 → 킥보드 GPS 점 |
| `search_sweep_deg` | 40, −40, 75, −75 | 태그를 못 찾을 때 둘러보는 방향 |
| `search_timeout_sec` | 60.0 | 둘러보기 시간 한도 |
| `search_radius_m` | 0 (캠퍼스 10.5) | 확장 탐색 반경, 0 = 끔 |
| `load_mode` | reverse | 뒤 램프 후진 적재 (`arm` = 예전 방식) |
| `align_spot_mode` | dock | `dock` 후진 도킹 · `scan` 자리 채점 · `nav_bridge` 예전 방식 |
| `dock_staging` · `dock_tries` | 3.5, 3.0, 2.5, 2.0 · 3 | 대기점 거리 후보 · 후진 도킹 횟수 |
| `pull_out_m` | 3.0 | 어긋났을 때 앞으로 빼는 거리 |
| `align_pos_tol` · `align_lat_tol` · `align_yaw_tol_deg` | 0.05 · 0.08 · 3.0 | 적재 직전 허용 오차 (앞뒤 m, 옆 m, 도) |
| `align_timeout_sec` | 90 (캠퍼스 120) | 정렬 시도 1번의 시간 한도 |
| `align_wait_sec` · `align_retries` | 5.0 · 2 | 자리 채점·예전 방식의 대기 · 재시도 |
| `load_time_sec` | 3.0 | 팔 서버가 없을 때 적재 정지 시간 |

## nav_bridge

| 이름 | 기본 | 설명 |
| --- | --- | --- |
| `v_max` · `w_max` | 0.22 · 1.0 (캠퍼스 1.2 · 1.0) | 최고 속도 (m/s · rad/s) |
| `min_turn_radius` | 1.8 | 최소 회전 반경 (m) |
| `k_rate_max` | 2.5 | 곡률 변화 속도 한계 1/(m·s) |
| `allow_reverse` | true | 후진 경로 허용 |
| `plan_time_budget_sec` | 2.5 | 계획 1번의 시간 예산 |
| `kin_replan_dev_m` | 0.6 | 이만큼 벗어나면 다시 계획 |
| `max_retries` | 2 | 목표당 재시도 |
| `goal_timeout_sec` | 120 (캠퍼스 1200) | 목표당 시간 한도 |
| `goal_clearance` · `inflation_radius` | 1.2 · 1.2 | 목표·경로의 장애물 여유 |
| `obstacle_stop_dist` · `backoff_m` | 0.15 · 0.6 | 앞 안전 정지 거리 · 막혔을 때 물러나는 최대 거리 |
| `scan_timeout_sec` · `pose_timeout_sec` | 1.0 · 1.0 | 센서 중단 감지 |

## 그 밖

| 노드 | 이름 | 기본 |
| --- | --- | --- |
| battery_manager | `initial_pct` · `charge_rate_pct_per_s` | 100 · 2.0 |
| dock_controller | `dock_mode` · `snap_drive_sec` | snap · 15.0 |
| sim_tag_detector | `hfov_deg` · `max_range` · `camera_offset_x` | 62.2 · 3.0 · 0.9125 |
| battery_manager | `k1_pct_per_m` · `k2_pct_per_s` | 1.0 · 0.02 (캠퍼스 0.02 · 0.01) |
| request_gateway | `max_range_m` | 500 (캠퍼스 1200) |
| scooter_fleet_sim | `gps_noise_sigma` | 1.0 |
| arm_loader | `time_scale` | 1.0 (2.0 = 2배 느리게) |

# 시나리오 목록

경북대 캠퍼스 시나리오 33개 (킥보드 219대). 기본 맵은 `knu_campus_flat`, k25 만 지형 맵 `knu_campus`.

| ID | 분류 | 내용 |
| --- | --- | --- |

**발표 데모 추천**

**k32** 하루 운영 종합 · **k08** 한 장소에 상태가 다른 7대 · **k13** 충전 구역 만석

표의 **상황 · 예상 결과 · 통과 기준**을 누르면 펼쳐집니다. 내용은 `src/kickboard_sim/config/scenarios_knu/README.md` 에서 가져왔습니다 (2026-11-29 기준).

SCOOTOVER — 경북대 ROS 2 텀 프로젝트 · 이 문서는 저장소의 README · KNU_COMMANDS · PIPELINE 과 소스 코드를 바탕으로 작성되었습니다.