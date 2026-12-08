# 요청 사유 우선순위 변경 작업 지시서

> 작성 2026-12-09. 이 문서는 **지시서**다. 아직 코드는 바뀌지 않았다.
> 순서대로 따라 하면 코드 · 생성물 · 문서를 모두 바꾸고, k00 ~ k10 을 kinematic 으로 다시 돌려 결과를 문서에 반영할 수 있다.

## 0. 무엇을 바꾸나

### 0-1. 사유 가중치

| 사유 | 코드 | 지금 | **바꿀 값** | 바꾸는 이유 |
|---|---|---|---|---|
| 통행 방해 신고 `OBSTRUCTION` | 5 | 4.0 | **4.0** (그대로) | 사람이 확인한 실제 방해 |
| 구역 밖 `OUT_OF_ZONE` | 2 | 2.0 | **3.0** | 로봇의 핵심 업무. 보행로·출입구·도로에 선 킥보드 |
| 넘어짐 `FALLEN` | 1 | 3.0 | **2.5** | 구역 밖에서 넘어졌으면 구역 밖(3.0)으로 잡힘. 남는 경우는 구역 안에서 넘어진 것 |
| 고장 `BROKEN` | 4 | 2.5 | **2.0** | 대여가 막힌 채 서 있을 뿐이라 급하지 않음. 구역 밖이면 3.0 으로 잡힘 |
| 신고 접수 `REPORTED` | 6 | 2.0 | **2.0** (그대로) | |
| 정렬 불량 `MISALIGNED` | 7 | 1.5 | **1.5** (그대로) | |
| 배터리 부족 `LOW_BATTERY` | 3 | 1.0 | **1.0** (그대로) | |

최고값 4.0 과 최저값 1.0 은 그대로다. 그래서 기아 방지 상한 `t_max` 는 바뀌지 않는다. 캠퍼스 맵은 3000 s, 교실 맵은 94 s 그대로다.

### 0-2. 사유를 고르는 방식

- **지금:** `scooter_fleet_sim.py` 가 정해진 순서대로 **처음 걸리는 사유 하나**만 고른다 (넘어짐 > 고장 > 구역 밖 > 배터리).
- **바꾼 뒤:** 해당되는 사유를 **모두 모아서 가중치가 가장 큰 것**을 고른다.
- 이걸 같이 바꾸지 않으면 모순이 생긴다. 구역 밖에 넘어진 킥보드는 2.5 를 받는데, 구역 밖에 멀쩡히 선 킥보드는 3.0 을 받아 더 앞서게 된다.
- 시나리오 생성기(`build_knu_scenarios.py`)는 이미 "사유 중 가장 큰 가중치"로 예상 순서를 계산한다(`priority()`). 바꾸면 실제 동작과 예상이 같은 규칙이 된다.

### 0-3. 바뀌지 않는 것 (확인 완료)

- **하역 목적지:** 고장 칸, 충전 스탠드, 일반 칸은 사유가 아니라 킥보드 상태(고장 코드, 배터리)로 정해진다. 구역 밖으로 접수된 고장 킥보드도 고장 칸으로 간다.
- **화면 색:** 킥보드 색과 상태 표시(`gz_utils.scooter_state`, `ops_monitor`)는 상태로 따로 계산한다. 넘어지면 빨강 그대로다.
- **요청 사유의 쓰임:** 사유는 대기열 점수(`queue_logic.score`)와 사용자 신고 병합(`merge_reason`)에만 쓰인다.
- **결과 검사:** `check_knu_runs.py` 는 처리 순서와 배정 구역을 보지 않고, 목적지 종류만 본다.

---

## 1. 준비

```bash
cd ~/Desktop/ROS_TermProject
git status --short          # 깨끗한지 확인. 다른 변경이 있으면 먼저 정리
git switch -c feat/priority-reweight
```

지난 실행 로그가 섞이지 않게 옮겨 둔다. 지우지 말 것.

```bash
mkdir -p ~/knu_out/before_reweight && mv ~/.ros/kickboard_ops/*.jsonl ~/knu_out/before_reweight/ 2>/dev/null; ls ~/.ros/kickboard_ops/
```

---

## 2. 코드 수정

### 2-1. `src/kickboard_robot/kickboard_robot/queue_logic.py`

13행의 가중치를 바꾸고, 사유 하나를 고르는 함수를 추가한다. 순수 함수로 두면 단위 테스트를 붙일 수 있다.

```python
REASON_WEIGHT = {FALLEN: 2.5, OUT_OF_ZONE: 3.0, LOW_BATTERY: 1.0, BROKEN: 2.0, OBSTRUCTION: 4.0, REPORTED: 2.0,
                 MISALIGNED: 1.5}
```

`merge_reason` 위에 다음 함수를 추가한다.

```python
def top_reason(reasons):
    """해당되는 사유들 중 가중치가 가장 큰 하나 (없으면 0). 킥보드 한 대의 요청 사유를 고를 때 쓴다."""
    return max(reasons, key=lambda r: REASON_WEIGHT.get(r, 0.0), default=0)
```

파일 맨 위 docstring 은 점수식 설명이므로 그대로 둔다.

### 2-2. `src/kickboard_robot/kickboard_robot/scooter_fleet_sim.py`

`report()` 안의 요청 조건(423행 근처)을 **순서 고르기에서 최댓값 고르기로** 바꾼다. 기존 조건(고장 칸에 세워진 고장 킥보드는 분류 끝, 충전 스탠드는 배터리 요청 없음, `silent`)은 그대로 지킨다.

바꾸기 전:

```python
        # 요청 조건 (가장 심각한 사유 하나): 넘어짐 > [고장] > 주차구역 밖 / [정렬 불량] > 배터리 부족
        reason = 0
        role = s.slot['role'] if s.slot is not None else None
        if s.tilt > self.tilt_th:
            reason = FALLEN
        elif fault and role != 'broken':
            reason = BROKEN
        elif fault:
            reason = 0                          # 고장 분류 칸에 반대 방향으로 세워짐 -> 분류 끝
        elif not in_zone:
            reason = MISALIGNED if area else OUT_OF_ZONE
        elif s.battery < self.batt_th and role != 'charge':
            reason = LOW_BATTERY
        if s.silent:
            reason = 0
```

바꾼 뒤:

```python
        # 요청 조건: 해당되는 사유를 모두 모아 가중치(queue_logic.REASON_WEIGHT)가 가장 큰 하나
        # (구역 밖 3.0 > 넘어짐 2.5 > 고장 2.0 > 정렬 불량 1.5 > 배터리 1.0)
        role = s.slot['role'] if s.slot is not None else None
        cands = []
        if s.tilt > self.tilt_th:
            cands.append(FALLEN)
        if fault and role != 'broken':
            cands.append(BROKEN)
        if not (fault and role == 'broken'):    # 고장 분류 칸에 반대 방향으로 세워짐 -> 분류 끝
            if not in_zone:
                cands.append(MISALIGNED if area else OUT_OF_ZONE)
            elif not fault and s.battery < self.batt_th and role != 'charge':
                cands.append(LOW_BATTERY)
        reason = top_reason(cands)
        if s.silent:
            reason = 0
```

- import 줄(46행)에 `top_reason` 을 추가한다: `from .queue_logic import ..., top_reason`
- 파일 맨 위 docstring 17행 `요청 사유: 넘어짐 > 고장(...) > 구역 밖 / 정렬 불량 > 배터리 부족` 을 `요청 사유: 해당 사유 중 가중치가 가장 큰 것 (구역 밖 > 넘어짐 > 고장 > 정렬 불량 > 배터리 부족). 고장 분류 칸·충전 스탠드 예외는 같음` 으로 고친다.

### 2-3. `src/kickboard_robot/kickboard_robot/gz_utils.py`

동작은 바꾸지 않는다. 31행 docstring 만 고친다. 이 함수는 화면 표시용 상태라 요청 사유와 순서가 달라진다.

```python
    """화면 표시용 상태 (요청 사유 가중치와는 별개): 넘어짐 > 고장 > 구역 밖 > 정렬 불량 > 배터리 부족 > 정상.
```

### 2-4. `src/kickboard_robot/test/test_logic.py`

**176 ~ 182행:** 새 가중치에서는 구역 밖(3.0)이 고장(2.0)보다 커서 테스트가 뒤집힌다. 테스트 의도는 "직선거리로는 A, 경로 길이로는 B"이므로 두 항목의 사유만 맞바꾼다.

```python
def test_ranked_uses_given_route_distance():
    near_by_road = ql.Item('road', ql.BROKEN, 10.0, 0.0, 0, 0, 0.0)
    behind_wall = ql.Item('wall', ql.OUT_OF_ZONE, 47.0, 0.0, 0, 0, 0.0)
```

계산해 보면 다음과 같다.
- 직선거리: wall 300 − 47 = 253, road 200 − 10 = 190 → wall
- 경로 길이: wall 300 − 178 = 122, road 190 → road

**새 테스트 추가 (파일 끝):**

```python
def test_top_reason_picks_highest_weight():
    assert ql.top_reason([]) == 0
    assert ql.top_reason([ql.FALLEN, ql.OUT_OF_ZONE]) == ql.OUT_OF_ZONE      # 구역 밖에 넘어짐 -> 3.0
    assert ql.top_reason([ql.BROKEN, ql.OUT_OF_ZONE]) == ql.OUT_OF_ZONE      # 구역 밖 고장 -> 3.0
    assert ql.top_reason([ql.FALLEN, ql.BROKEN]) == ql.FALLEN                # 구역 안에서 넘어진 고장 -> 2.5
    assert ql.top_reason([ql.MISALIGNED, ql.LOW_BATTERY]) == ql.MISALIGNED


def test_reason_weight_order():
    w = ql.REASON_WEIGHT
    assert w[ql.OBSTRUCTION] > w[ql.OUT_OF_ZONE] > w[ql.FALLEN] > w[ql.BROKEN] > w[ql.MISALIGNED] > w[ql.LOW_BATTERY]
```

**영향 없음을 확인할 테스트:**
- `test_logic.py:24~30` (기아 방지): FALLEN 끼리 비교라 영향 없음
- `test_pipeline_logic.py:220~223` (병합): 사유 갱신만 확인하므로 영향 없음

### 2-5. `src/kickboard_sim/scripts/build_knu_scenarios.py`

**46 ~ 54행 `REASONS` 표:**

```python
REASONS = {                 # 요청 사유 -> (코드, 표시 이름, 우선순위 가중치). queue_logic.REASON_WEIGHT 와 같게
    'obstruction': (5, '통행 방해 신고', 4.0),     # 출입구·점자블록·통로를 막았다는 사용자 신고
    'illegal': (2, '불법 주차', 3.0),            # 주차구역 밖, 금지 장소(출입구 앞·잔디·도로)
    'fallen': (1, '넘어짐', 2.5),
    'broken': (4, '고장', 2.0),
    'reported': (6, '신고 접수', 2.0),           # 방치·기타 사용자 신고
    'misaligned': (7, '정렬 불량', 1.5),         # 주차구역 안이지만 슬롯에 바르게 서 있지 않음
    'low_battery': (3, '배터리 부족', 1.0),
}
```

**시나리오 문장 (`SCENARIOS` 안, 손으로 쓴 글):**

| 행 | 시나리오 | 할 일 |
|---|---|---|
| 525 | k08 | `우선순위(넘어짐 > 고장 > 불법 주차 > 정렬 불량 > 배터리)` → `우선순위(구역 밖 > 넘어짐 > 고장 > 정렬 불량 > 배터리, 구역 밖에서 넘어지거나 고장 나면 구역 밖으로 침)` |
| 496 | (넘어짐 시나리오) | `넘어짐 요청은 다른 요청보다 먼저 처리한다` 가 새 규칙에서도 맞는지 확인한다. 그 킥보드의 사유에 불법 주차가 있으면 3.0 이라 맞다. 구역 안이면 2.5 라 구역 밖 요청보다 뒤가 되므로 문장을 고친다 |
| 537 | k09 | `넘어짐으로 높은 우선순위로` → 사유가 넘어짐 + 불법 주차라서 3.0 이다. `구역 밖에 넘어져 높은 우선순위로` 로 고친다 |

다른 시나리오 문장에 우선순위 표현이 더 있는지 다시 찾는다.

```bash
grep -n -E "우선순위|먼저|급한" src/kickboard_sim/scripts/build_knu_scenarios.py
```

생성기의 README 문구(1009 ~ 1013행)는 `REASONS` 표에서 자동으로 만들어지므로 손대지 않는다.

### 2-6. 손대지 않는 파일 (기록물)

다음 파일은 당시 기록이므로 고치지 않는다.
- `patches_for_team/CAMPUS_SIM_CHANGES.md`
- `docs/meetings/*`
- `GUIDE_2026-11-16.html`
- `docs/SIM_GUIDE.html`
- `docs/meetings/midterm_2026-11-24.html`

---

## 3. 생성물 다시 만들기

```bash
cd ~/Desktop/ROS_TermProject/src/kickboard_sim
python3 scripts/build_knu_scenarios.py
cd ~/Desktop/ROS_TermProject
git diff --stat src/kickboard_sim/config/scenarios_knu/
```

**확인할 것:** 생성기는 고정 시드(`random.Random(seed)`)라 좌표는 바뀌지 않아야 한다.

```bash
git diff -U0 src/kickboard_sim/config/scenarios_knu/*.yaml | grep -E "^[-+]" | grep -v -E "^(\+\+\+|---)" | grep -v -E "order:|mission:|zone:|hint:" | head
```

- 출력이 비어 있어야 한다. 좌표(`scooters:` 의 x, y)가 바뀌었으면 **멈추고** 원인을 확인한다.
- 바뀌어도 되는 것:
  - `expected` 의 `order`
  - 미션 문장
  - `zone`, `hint`: 우선순위 순으로 빈 칸을 배정하므로, 칸이 모자란 시나리오에서는 배정 구역이 바뀔 수 있다

생성기가 함께 다시 쓰는 파일은 다음과 같다.
- `src/kickboard_sim/config/scenarios_knu/k00.yaml ~ k32.yaml`
- `catalog.json`
- `catalog.html`
- `README.md` (사유 가중치 표, k08 미션 문장 등)

문서 쪽 복사본을 맞춘다. 두 파일은 지금 바이트 단위로 같다.

```bash
cp src/kickboard_sim/config/scenarios_knu/catalog.html docs/knu_results/scenario_catalog.html
```

**k08 의 새 예상 순서:**
- 3번(넘어짐 + 불법 주차), 4번(불법 주차 + 배터리), 5번(고장 + 불법 주차), 6번(불법 주차)이 모두 3.0 이 된다.
- 순서는 생성기 규칙(같은 점수면 먼저 생긴 것, 도크에서 가까운 것)으로 정해지고, 7번(정렬 불량 1.5)이 마지막이다.
- 재생성 결과에서 확인한다.

---

## 4. 문서 수정

### 4-1. `docs/site/index.html`

| 위치 | 바꿀 내용 |
|---|---|
| 621행 계산 예시 A | `넘어짐 (3.0)` … `300 + 60 − 300 = 60` → `구역 밖 (3.0)` 으로 바꾸면 숫자를 그대로 둘 수 있다. 넘어짐으로 두려면 `넘어짐 (2.5)` … `250 + 60 − 300 = 10` 으로 고친다. 어느 쪽이든 순서 C → A → B 는 같다 |
| 633 ~ 639행 요청 사유 표 | 아래 표로 바꾼다 (가중치 내림차순) |
| 표 바로 아래 | "왜 이렇게 했나" 상자를 추가한다 (아래 문구) |
| 646행 t_max 식 (`ΔR_max`) | 그대로 둔다. 최대 4.0 − 최소 1.0 = 3.0 이 변하지 않는다 |
| 1188행 How-to "대기열 가중치 바꾸기" | `사유별 R 값(REASON_WEIGHT)은 queue_logic.py 에 있습니다.` → `사유별 R 값(REASON_WEIGHT)은 queue_logic.py 에 있고, 시나리오 생성기 build_knu_scenarios.py 의 REASONS 표도 같은 값으로 맞춰야 합니다. 킥보드 한 대에 사유가 여럿이면 R 이 가장 큰 사유로 접수합니다(top_reason).` 으로 고친다 |
| 1983행 `const SD` 의 k08 | 미션 문장과 표의 "순서" 칸을 재생성된 `k08.yaml` 의 `expected.order` 로 맞춘다. 다른 시나리오도 `git diff` 에서 `order:` 가 바뀐 것만 같은 방식으로 고친다. 이 데이터를 만드는 스크립트는 없으므로 손으로 고친다 |
| ref-status (`id="ref-status"`) | k00 ~ k10 결과 행과 칸은 6장의 재실행 결과로 다시 쓴다 |

새 요청 사유 표:

```html
<tr><td>통행 방해 신고 <code>OBSTRUCTION</code></td><td>5</td><td>4.0</td><td>사용자 신고</td></tr>
<tr><td>불법 주차 <code>OUT_OF_ZONE</code></td><td>2</td><td>3.0</td><td>펌웨어: 구역 밖</td></tr>
<tr><td>넘어짐 <code>FALLEN</code></td><td>1</td><td>2.5</td><td>펌웨어: 기울기 &gt; 45°</td></tr>
<tr><td>고장 <code>BROKEN</code></td><td>4</td><td>2.0</td><td>펌웨어 자가진단</td></tr>
<tr><td>신고 접수 <code>REPORTED</code></td><td>6</td><td>2.0</td><td>사용자 신고</td></tr>
<tr><td>정렬 불량 <code>MISALIGNED</code></td><td>7</td><td>1.5</td><td>주차 칸 6 m 안, 칸 밖</td></tr>
<tr><td>배터리 부족 <code>LOW_BATTERY</code></td><td>3</td><td>1.0</td><td>펌웨어: &lt; 20%</td></tr>
```

추가할 상자:

```html
<div class="adm tip"><b class="t">왜 이렇게 했나</b><p>이 로봇의 핵심 일은 아무 데나 세워진 킥보드를 제자리로 돌려놓는 것이라 구역 밖을 사람 신고(통행 방해) 다음으로 둡니다. 고장 킥보드는 대여가 막힌 채 서 있을 뿐이라 급하지 않습니다. 킥보드 한 대에 여러 사유가 겹치면 가중치가 가장 큰 사유 하나로 접수합니다. 그래서 구역 밖에서 넘어졌거나 고장 난 킥보드는 구역 밖(3.0)으로 잡힙니다. 하역 목적지(고장 칸 · 충전 스탠드 · 일반 칸)는 사유가 아니라 킥보드 상태로 정합니다.</p></div>
```

### 4-2. `README.md` (저장소 루트)

| 행 | 지금 | 바꿀 내용 |
|---|---|---|
| 541 | `넘어짐(3.0)은 배터리 부족(1.0)보다 200 m, 불법 주차(2.0)보다 100 m 멀어도 먼저 뽑힌다.` | `구역 밖(3.0)은 배터리 부족(1.0)보다 200 m, 고장(2.0)보다 100 m 멀어도 먼저 뽑힌다.` |
| 542 | `사유 순서(통행 방해 4.0 > 넘어짐 3.0 > 고장 2.5 ...)는 그대로다.` | `사유 순서는 2026-12-09 에 통행 방해 4.0 > 구역 밖 3.0 > 넘어짐 2.5 > 고장·신고 2.0 > 정렬 불량 1.5 > 배터리 1.0 으로 바꿨다 (docs/PLAN_PRIORITY_REWEIGHT.md).` |
| 563 | `넘어짐(3.0)이 신고(2.0)로 덮여` | `넘어짐(당시 3.0, 지금 2.5)이 신고(2.0)로 덮여` |

`README.md:365` 의 t_max 식(최대 4.0 − 최소 1.0)은 그대로 맞다.

변경 기록 표(578행 근처의 날짜·역할 표)를 쓰고 있다면 한 줄 추가한다. 예: `요청 사유 가중치 변경(구역 밖 3.0 · 넘어짐 2.5 · 고장 2.0), 사유는 해당 중 최댓값`.

### 4-3. `src/kickboard_sim/config/scenarios_knu/README.md`

3장에서 다시 생성되므로 손으로 고치지 않는다. 사유 표와 k08 미션 문장이 바뀌었는지만 확인한다.

### 4-4. 다른 md 문서

```bash
grep -rn -E "넘어짐 ?\(?3(\.0)?\)?|고장 ?\(?2\.5|불법 주차 ?\(?2\.0|넘어짐 *(>|&gt;) *고장" --include=*.md --include=*.html . | grep -v -E "^\./(build|install|log|results|archive|patches_for_team)/|docs/meetings|GUIDE_2026|SIM_GUIDE"
```

이 명령에 남는 것이 없어야 한다. 예외는 `docs/knu_results/*` 의 지난 실행 기록으로, 6장에서 새 결과로 바뀐다.

---

## 5. 빌드와 테스트

```bash
cd ~/Desktop/ROS_TermProject
colcon build --packages-select kickboard_robot kickboard_sim --symlink-install
source install/setup.bash
```

설치본이 소스와 같은지 확인한다. 예전에 설치본이 낡아서 고친 코드가 안 돈 적이 있다.

```bash
for f in queue_logic.py scooter_fleet_sim.py gz_utils.py; do cmp src/kickboard_robot/kickboard_robot/$f $(python3 -c "import kickboard_robot,os;print(os.path.dirname(kickboard_robot.__file__))")/$f && echo "same $f"; done
```

테스트는 열려 있는 시뮬레이션과 섞이지 않게 다른 도메인에서 돌린다.

```bash
cd src/kickboard_robot && ROS_DOMAIN_ID=79 python3 -m pytest -q test/ ; cd ../..
```

- 기대 결과: **119 passed**. 기존 117개에 2-4 의 새 테스트 2개가 더해진다. 실패가 있으면 6장으로 넘어가지 않는다.

---

## 6. k00 ~ k10 재실행 (kinematic)

```bash
cd ~/Desktop/ROS_TermProject
date | tee ~/knu_out/reweight_start.txt
./run_all_knu.sh --kinematic -j 2 k00 k01 k02 k03 k04 k05 k06 k07 k08 k09 k10 2>&1 | tee ~/knu_out/reweight_run.log
```

- **걸리는 시간:** 2026-12-08 같은 조건에서 k00 ~ k10 에 약 2시간 걸렸다. k00 은 시간 제한 60분을 다 쓴다.
- **결과 위치:**
  - 요약: `results/knu_<날짜_시각>/summary.txt`
  - 리플레이: `results/ops_replay.html`
  - 시나리오별 로그: `results/knu_<날짜_시각>/k00.log` 등, 원본은 `~/.ros/kickboard_ops/*.jsonl`
- **중간에 멈춰야 하면:** Ctrl+C 를 누르면 그때까지의 결과로 요약과 리플레이를 만든다.

### 6-1. 결과 확인

1. **summary.txt 의 통과/부분**
   - 2026-12-08 결과는 통과 8 · 부분 3 이었다. k00(시간 부족), k01(좁은 틈에 끼임), k10(충전소 뒤 킥보드)이다.
   - 세 원인 모두 우선순위와 무관하므로 같은 판정이 나올 가능성이 높다.
   - 다른 시나리오에서 새로 부분/실패가 나오면 원인을 기록한다.
2. **실제 처리 순서**

   ```bash
   for k in k02 k03 k08 k09; do echo "== $k"; grep -h "다음 대상" $(ls -d results/knu_* | tail -1)/$k.log | sed 's/.*다음 대상/다음 대상/' ; done
   ```

   - 로그 경로가 다르면 `ls results/knu_*/` 로 찾는다.
   - k08 에서는 구역 밖 사유 4대가 정렬 불량(7번)보다 먼저 처리되는지 본다.
   - 실제 순서는 거리와 대기 시간 때문에 `expected.order` 와 다를 수 있다. 그 경우 로그의 점수로 설명할 수 있으면 정상이다. 점수 = 100 × 가중치 + 0.5 × 대기 − 경로 길이.
3. **사유 접수**

   ```bash
   grep -h "요청 .*accepted" $(ls -d results/knu_* | tail -1)/k08.log
   ```

   - 3번과 5번이 `OUT_OF_ZONE` 으로 접수됐는지 확인한다. 바꾸기 전에는 3번 FALLEN, 5번 BROKEN 이었다.

### 6-2. 결과를 문서에 반영

| 파일 | 할 일 |
|---|---|
| `docs/knu_results/ops_replay.html` | `results/ops_replay.html` 로 교체 |
| `docs/knu_results/scenario_results.txt` | 머리말 고치기: 날짜, 커밋(가중치 변경 커밋), `pytest 119 passed`, `kinematic -j 2, k00 ~ k10`, Gazebo 안 돌림. 부분 판정 시나리오의 원인 메모 다시 쓰기. 그 아래에 새 `summary.txt` 를 붙인다 |
| `docs/knu_results/README.md` | "현재 코드 (2026-12-08 kinematic 실행 기록)" 를 새 날짜로 바꾸고, "검증 결과 요약" 숫자를 새 결과로 바꾼다 |
| `docs/site/index.html` ref-status | pytest 개수, kinematic 통과/부분 개수, k00 ~ k10 칸, 날짜 |
| `docs/site/index.html` 향후 과제 | k00 · k01 · k10 항목의 수치가 바뀌었으면 맞춘다 |

**수치 원칙:** 실제로 나온 결과만 쓴다. 다시 돌리지 않은 것은 "안 돌림"으로 적는다.

---

## 7. 커밋

`results/`, `build/`, `install/`, `log/` 는 커밋하지 않는다.

```bash
git add src/kickboard_robot/kickboard_robot/queue_logic.py src/kickboard_robot/kickboard_robot/scooter_fleet_sim.py \
        src/kickboard_robot/kickboard_robot/gz_utils.py src/kickboard_robot/test/test_logic.py \
        src/kickboard_sim/scripts/build_knu_scenarios.py src/kickboard_sim/config/scenarios_knu/
git commit -m "feat(queue): 구역 밖 3.0 > 넘어짐 2.5 > 고장 2.0, 사유는 해당 중 최댓값"
```

```bash
git add README.md docs/site/index.html docs/knu_results/ docs/PLAN_PRIORITY_REWEIGHT.md
git commit -m "docs: 요청 사유 우선순위 변경과 k00-k10 재실행 결과 반영"
```

```bash
git status --short          # results/ 등이 올라가지 않았는지 확인
```

---

## 8. 완료 조건

- [ ] `REASON_WEIGHT` 와 `build_knu_scenarios.REASONS` 의 가중치가 같다
- [ ] `scooter_fleet_sim` 이 `top_reason()` 으로 사유를 고른다
- [ ] pytest 119 passed (도메인 분리, 설치본 = 소스)
- [ ] 시나리오 재생성 diff 에 좌표 변화가 없다
- [ ] `index.html` 사유 표 · 계산 예시 · `SD` 순서 · ref-status, `README.md` 541 · 542 · 563 행을 고쳤다
- [ ] 4-4 의 grep 결과에 남은 옛 숫자가 없다
- [ ] k00 ~ k10 kinematic 재실행 결과를 `docs/knu_results` 와 `index.html` 에 반영했다
- [ ] k08 에서 3번 · 5번이 `OUT_OF_ZONE` 으로 접수된 것을 로그로 확인했다

## 9. 주의

- 2026-12-08 에 제출 전 코드 동결을 합의했다. 이 작업은 그 결정을 바꾸는 것이므로 팀에 먼저 알린다.
- 발표 자료에 사유 순서가 있으면 함께 고친다.
- Gazebo 결과(11-27)는 옛 가중치 기준이다. 문서에서 Gazebo 칸은 "옛 우선순위 기준"으로 표시하거나 다시 돌린다.
