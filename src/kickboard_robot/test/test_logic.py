import math
import random

import numpy as np
import pytest

from kickboard_robot import queue_logic as ql
from kickboard_robot.geo import GeoConverter
from kickboard_robot.motion import GoToController, standoff_point


def test_geo_roundtrip_under_10cm():
    g = GeoConverter(37.5665, 126.9780)
    for _ in range(200):
        x, y = random.uniform(-200, 200), random.uniform(-200, 200)
        lat, lon = g.to_latlon(x, y)
        x2, y2 = g.to_map(lat, lon)
        assert math.hypot(x - x2, y - y2) < 0.1


def test_merge_keeps_aging_and_scores():
    w = ql.Weights(10, 1, 5)
    far = ql.Item('far', ql.LOW_BATTERY, 10, 0, 0, 0, t_enqueued=0)
    near = ql.Item('near', ql.FALLEN, 1, 0, 0, 0, t_enqueued=50)
    # t=50: near 이 우선
    assert ql.ranked([far, near], 50, (0, 0), w)[0].id == 'near'
    # 상한을 넘기면 far 가 어떤 새 항목에도 밀리지 않음
    tmax = ql.starvation_bound(w, d_max=10)
    fresh = ql.Item('new', ql.FALLEN, 0, 0, 0, 0, t_enqueued=tmax + 1)
    assert ql.ranked([far, fresh], tmax + 1, (0, 0), w)[0].id == 'far'


def test_standoff_and_controller_converge():
    gx, gy, gyaw = standoff_point((5, 0), (0, 0), 0.8)
    assert abs(gx - 4.2) < 1e-9 and abs(gy) < 1e-9 and abs(gyaw) < 1e-9
    c = GoToController()
    x, y, th = 0.0, 0.0, math.pi / 2
    for _ in range(4000):
        v, w, done = c.step((x, y, th), (gx, gy, gyaw))
        if done:
            break
        th += w * 0.05
        x += v * math.cos(th) * 0.05
        y += v * math.sin(th) * 0.05
    assert done and math.hypot(x - gx, y - gy) < 0.06


def test_free_standoff_avoids_walls():
    import os
    from kickboard_robot.occupancy import OccupancyMap, free_standoff
    here = os.path.dirname(__file__)
    m = OccupancyMap(os.path.join(here, '..', '..', 'kickboard_sim', 'maps', 'kickboard_world.yaml'))
    assert m.is_free(0.0, 0.0, 0.45)
    assert not m.is_free(4.8, 0.0, 0.45)          # 동쪽 벽(x=5) 근처
    # GPS 오차로 킥보드가 벽 밖(5.4, -0.6)에 찍힌 경우에도 목표는 벽에서 0.45 m 이상
    g = free_standoff(m, (5.4, -0.6), (-4.0, 0.0), 0.8, 0.45)
    assert g is not None and m.is_free(g[0], g[1], 0.45)
    # 선반(0, 3.6) 바로 아래 킥보드: 로봇 쪽 방향이 막히면 다른 각도로
    g = free_standoff(m, (0.0, 2.9), (0.0, 5.0), 0.8, 0.45)
    assert g is not None and m.is_free(g[0], g[1], 0.45)


def test_drop_zone_spots():
    from kickboard_robot.drop_zones import choose_plan, edge_plans, free_spots
    zone = [[-3.0, 2.3], [-1.0, 2.3], [-1.0, 3.7], [-3.0, 3.7]]
    plans = edge_plans('A', zone)
    assert len(plans) == 4
    south = min(plans, key=lambda p: p['robot'][1])
    assert abs(south['robot'][1] - (2.3 - 1.62)) < 1e-9          # 뒤 하차: 킥보드(변 안 0.45)가 로봇 뒤 2.07 m
    assert abs(south['robot'][2] + math.pi / 2) < 1e-9          # 구역(북쪽)을 등짐
    assert len(south['spots']) == 4
    for x, y, yaw in south['spots']:
        assert -3.0 < x < -1.0 and 2.3 < y < 3.7                  # 구역 안
        # 뒤 하차 끝 자리(로봇 뒤 2.07 m, 옆 0.27)에서 arm_loader 가 보정할 수 있는 거리·방향
        assert math.hypot(x - south['robot'][0], y - (south['robot'][1] + 2.07)) < 1.5
        assert abs(yaw - south['robot'][2]) < 1e-9
    plan, fs = choose_plan(plans, [], (-2.0, 0.0))
    assert plan is south and len(fs) == 4
    used = [(s[0], s[1]) for s in south['spots']]
    assert free_spots(south, used) == []
    plan2, _ = choose_plan(plans, used, (-2.0, 0.0))
    assert plan2 is not south


def test_nearby_drop_opportunistic():
    """근처 주차구역 하역 판정 (D 요청, 2026-11-17)"""
    from kickboard_robot.drop_zones import choose_plan, edge_plans, nearby_drop
    zone_b = [[2.0, -3.7], [4.0, -3.7], [4.0, -2.3], [2.0, -2.3]]
    north = max(edge_plans('B', zone_b), key=lambda p: p['robot'][1])      # 실제 맵에서 쓰는 변 (3.0, -0.68)
    plans = [north]
    pick = (2.34, -2.31)                         # s5: 1번(3.5, -3.0)을 실으러 서는 자리
    d = nearby_drop(plans, [], pick, need=2, max_dist=2.0)
    assert d is not None and abs(d - math.hypot(3.0 - 2.34, -0.68 + 2.31)) < 1e-6
    assert nearby_drop(plans, [], pick, need=2, max_dist=0.0) is None      # 0 = 끔 (예전 동작)
    assert nearby_drop(plans, [], pick, need=0, max_dist=2.0) is None      # 내릴 킥보드 없음
    assert nearby_drop(plans, [], (-3.548, 0.0), need=1, max_dist=2.0) is None   # 먼 곳 (도킹 자리)
    used = [(s[0], s[1]) for s in north['spots']]
    assert nearby_drop(plans, used, pick, need=1, max_dist=2.0) is None    # 빈 자리 없음 -> 기존 경로
    # start_drop 이 실제로 고르는 자리와 같은 자리로 판정
    assert choose_plan(plans, [], pick, need=2)[0] is north


def test_charger_spots_reachable_from_dock():
    from kickboard_robot.drop_zones import charger_spots
    spots = charger_spots(-4.548, 0.0, 0.0)
    assert len(spots) == 4
    turret = (-4.548 + 1.0 - 0.5, 0.0)          # 도킹 거리 1.0, 로봇 중심 앞 0.5 m (로봇은 -x 를 봄)
    for x, y, yaw in spots:
        assert abs(y) >= 0.8 - 1e-9                # 로봇(폭 ±0.45)과 충전소(±0.3) 옆
        assert math.hypot(x - turret[0], y - turret[1]) < 1.3


def test_planner_avoids_obstacle():
    from kickboard_robot.planner import Costmap, free_spot
    cm = Costmap(0.0, 0.0, 6.0, 4.0, res=0.1)
    cm.static[0, :] = cm.static[-1, :] = True
    cm.static[:, 0] = cm.static[:, -1] = True
    # 가운데 기둥 (킥보드처럼 라이다로 본 장애물): x 3.0, y 1.0~3.0
    cm.update_scan(1.0, 2.0, 0.0, [2.0] * 3, -0.1, 0.1, 0.12, 3.5, t=0.0)
    for y in np.arange(1.0, 3.01, 0.1):
        j, i = cm.cell(3.0, y)
        cm.seen[j, i] = 0.0
    path = cm.plan((1.0, 2.0), (5.0, 2.0), t=0.0)
    assert path is not None and abs(path[-1][0] - 5.0) < 1e-9
    d = cm.distance(0.0)
    pts = [(1.0, 2.0)] + path
    for a, b in zip(pts[:-1], pts[1:]):
        for k in range(21):
            x, y = a[0] + (b[0] - a[0]) * k / 20, a[1] + (b[1] - a[1]) * k / 20
            assert d[cm.cell(x, y)] >= 0.47 - 1e-6        # 로봇 반폭보다 가까이 가지 않음
    g = free_spot(cm, (3.0, 2.0), (1.0, 2.0), 1.3, 0.85, 0.0)
    assert g is not None and cm.dist_at(g[0], g[1], 0.0) >= 0.85


def test_sim_localizer_map_odom():
    pytest.importorskip('rclpy')   # ROS 2 환경에서만 (모듈이 rclpy 를 import)
    from kickboard_robot.sim_localizer import compose_map_odom
    # odom 원점이 map (-3.548, 0) 에서 180° 돌아 있고, 로봇이 odom 에서 (1, 0.5, 0.3) 에 있을 때
    mx, my, myaw = -3.548, 0.0, math.pi
    ox, oy, oth = 1.0, 0.5, 0.3
    truth = (mx + math.cos(myaw) * ox - math.sin(myaw) * oy, my + math.sin(myaw) * ox + math.cos(myaw) * oy,
             myaw + oth)
    x, y, yaw = compose_map_odom(truth, (ox, oy, oth))
    assert abs(x - mx) < 1e-9 and abs(y - my) < 1e-9 and abs(math.atan2(math.sin(yaw - myaw), math.cos(yaw - myaw))) < 1e-9


def test_planner_same_cell_goal():
    from kickboard_robot.planner import Costmap
    cm = Costmap(0.0, 0.0, 4.0, 4.0, res=0.1)
    path = cm.plan((2.01, 2.01), (2.04, 2.03), t=0.0)
    assert path == [(2.04, 2.03)]


def test_goto_hysteresis_no_translate_on_small_drift():
    """도착 후 목표가 pos_tol 을 조금 넘게(<= pos_tol_exit) 흔들려도 이동 단계로 돌아가지 않고 방향만 맞춘다."""
    c = GoToController(pos_tol=0.02, yaw_tol=math.radians(2.0), allow_reverse=True)
    assert abs(c.pos_tol_exit - 0.05) < 1e-12
    pose = (0.0, 0.0, 0.0)
    v, w, done = c.step(pose, (0.01, 0.0, math.pi / 2))      # 1 cm: 도착, 방향 맞춤 중
    assert c.arrived and v == 0.0 and w > 0.0 and not done
    # 목표가 옆으로 3 cm 흔들림 (pos_tol 초과, pos_tol_exit 이하) -> 여전히 회전만, 목표 방향으로 회전
    v, w, done = c.step(pose, (0.0, -0.03, math.pi / 2))
    assert c.arrived and v == 0.0 and w > 0.0 and not done
    v, w, done = c.step((0.0, 0.0, math.pi / 2), (0.0, -0.03, math.pi / 2))
    assert done
    # pos_tol_exit 를 넘으면 다시 이동 단계
    v, w, done = c.step((0.0, 0.0, math.pi / 2), (0.10, 0.0, math.pi / 2))
    assert not c.arrived and not done
    # 이전 동작(히스테리시스 없음)이었다면 3 cm 목표를 향해 -90° 회전했을 것
    c2 = GoToController(pos_tol=0.02, pos_tol_exit=0.02, allow_reverse=True)
    c2.step(pose, (0.01, 0.0, math.pi / 2))
    v, w, _ = c2.step(pose, (0.0, -0.03, math.pi / 2))
    assert w < 0.0


def test_ranked_uses_given_route_distance():
    near_by_road = ql.Item('road', ql.BROKEN, 10.0, 0.0, 0, 0, 0.0)
    behind_wall = ql.Item('wall', ql.OUT_OF_ZONE, 47.0, 0.0, 0, 0, 0.0)
    w, items = ql.Weights(100.0, 0.5, 1.0), [near_by_road, behind_wall]
    assert ql.ranked(items, 0.0, (0.0, 0.0), w)[0].id == 'wall'                 # 직선거리
    path = {'road': 10.0, 'wall': 178.0}
    assert ql.ranked(items, 0.0, (0.0, 0.0), w, lambda xy, it: path[it.id])[0].id == 'road'


def test_top_reason_picks_highest_weight():
    assert ql.top_reason([]) == 0
    assert ql.top_reason([ql.FALLEN, ql.OUT_OF_ZONE]) == ql.OUT_OF_ZONE      # 구역 밖에 넘어짐 -> 3.0
    assert ql.top_reason([ql.BROKEN, ql.OUT_OF_ZONE]) == ql.OUT_OF_ZONE      # 구역 밖 고장 -> 3.0
    assert ql.top_reason([ql.FALLEN, ql.BROKEN]) == ql.FALLEN                # 구역 안에서 넘어진 고장 -> 2.5
    assert ql.top_reason([ql.MISALIGNED, ql.LOW_BATTERY]) == ql.MISALIGNED


def test_reason_weight_order():
    w = ql.REASON_WEIGHT
    assert w[ql.OBSTRUCTION] > w[ql.OUT_OF_ZONE] > w[ql.FALLEN] > w[ql.BROKEN] > w[ql.MISALIGNED] > w[ql.LOW_BATTERY]
