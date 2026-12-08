# 경북대 캠퍼스 킥보드 수거 로봇 — 결과물

아래 표의 링크를 누르면 브라우저에서 바로 열린다. 처음 열 때 "One more step" 화면이 나오면 **Open the page** 를 누른다.

| 결과물 (눌러서 열기) | 내용 | 기준 |
|---|---|---|
| [캠퍼스 지도 — campus_map_viewer.html](https://raw.githack.com/heechankim23/ROS_TermProject/main/docs/knu_results/campus_map_viewer.html) | 2D · 3D, 일반 주차구역 31곳 · 충전 주차구역 5곳 (C2·C4·C5·C7·C8) | **현재 코드** (12-08 에 `src/kickboard_sim/maps/knu_campus_viewer.html` 복사) |
| [시나리오 목록 — scenario_catalog.html](https://raw.githack.com/heechankim23/ROS_TermProject/main/docs/knu_results/scenario_catalog.html) | 33개 시나리오의 상황 · 임무 · 예상 결과 | **현재 코드** (12-09 에 `src/kickboard_sim/config/scenarios_knu/catalog.html` 복사) |
| [운영 리플레이 — ops_replay.html](https://raw.githack.com/heechankim23/ROS_TermProject/main/docs/knu_results/ops_replay.html) | 시나리오별 로봇 이동 · 이유 · 목적지 · 정렬 결과 (k00~k10, 4 MB) | **현재 코드** (2026-12-09 kinematic 실행 기록) |
| [시나리오 검증 결과 — scenario_results.txt](scenario_results.txt) | 시나리오별 통과 / 부분, 부분인 원인 | **현재 코드** (2026-12-09 kinematic 실행 기록) |

> **리플레이와 검증 결과는 2026-12-09 에 요청 사유 가중치를 바꾼 코드(커밋 0e1eacd)로 돌린 일부 기록이다.**
> `./run_all_knu.sh --kinematic -j 2` 로 k00~k10 만 돌렸다 (모두 끝까지 실행, k00 · k10 은 60분 시간 초과).
> k11~k32 와 Gazebo 실행은 들어 있지 않다. 나머지는 `run_all_knu.sh` 로 새로 돌린 뒤 이 폴더에 다시 복사한다
> (`results/knu_<날짜>/summary.txt`, `results/ops_replay.html`).
> 지도와 시나리오 목록은 생성 스크립트(`build_knu_campus.py`, `build_knu_scenarios.py`)를 다시 돌리면 `src/` 쪽 파일이 바뀌니, 그때 여기에도 다시 복사한다.

깃허브 파일 목록에서 html 파일을 직접 누르면 코드로만 보이고, `ops_replay.html` 은 크기가 커서
"can't show files that are this big" 로 나온다. **위 표의 링크로 열면 된다.**
내려받아 보려면: 위 링크로 연 페이지에서 Ctrl+S 로 저장한 뒤 더블클릭.

## 검증 결과 요약 (2026-12-09 실행, kinematic)

- 실행한 11개 중 **통과 8 · 부분 3** (예상 처리와 실제 처리 비교, `check_knu_runs.py`). 12-08 실행과 판정이 같다. k11~k32 는 기록 없음.
- 통과: k02 · k03 · k04 · k05 · k06 · k07 · k08 · k09
- 부분 (코드는 고치지 않고 원인만 기록, 자세한 내용은 [scenario_results.txt](scenario_results.txt))
  - k00 (46/56, 12-08 은 48/56): 로봇 이상 없음. 처리 대상 16대를 60분 제한 안에 다 하지 못함 (6대 적재 · 6대 하역, #56 확장 탐색 중 로봇 배터리 부족으로 복귀한 뒤 시간 초과)
  - k01 (2/3): #3 으로 가는 경로를 찾지 못해 3회 실패 → FAILED
  - k10 (0/1): 시작부터 충전소 뒤쪽 장애물 감지로 도크를 나오지 못함. 60분 내내 풀리지 않고 시간 초과
- 실행 방법: 저장소 맨 위 [KNU_COMMANDS.md](../../KNU_COMMANDS.md)
