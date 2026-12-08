#!/usr/bin/env python3
"""맵·시나리오 사전 점검 (시뮬레이션을 돌리기 전에 배치 실수를 잡는다).

  source install/setup.bash
  python3 src/kickboard_sim/scripts/check_env.py knu_campus_flat          # 맵만
  python3 src/kickboard_sim/scripts/check_env.py knu_campus_flat k08      # 맵 + 시나리오 (config/scenarios_knu, 시나리오도 이 맵에서 점검)
  python3 src/kickboard_sim/scripts/check_env.py --all                    # config/scenarios_knu 의 모든 시나리오 (각 시나리오의 map 키)

경북대 캠퍼스처럼 큰 맵(맵 설정에 map_json 이 있는 맵)은 nav_bridge 와 같은 campus_nav 로 거리를 잰다 (1 m 격자 큰 경로).

점검 항목
  맵      : 도킹·pre-dock 지점이 비어 있는가 / 주차구역마다 로봇이 설 자리가 있는가 / 충전소에서 각 구역까지 길이 있는가
  시나리오 : 킥보드마다 (GPS 오차가 없다고 할 때) 로봇팔이 닿는 빈 자리가 있는가 / 거기까지 길이 있는가
             -> '도달 불가'가 의도한 것(진입 금지 구역 안 등)인지 확인하라는 뜻이지, 항상 오류는 아니다
"""
import glob
import math
import os
import sys

import yaml

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), 'kickboard_robot'))
from kickboard_robot.drop_zones import edge_plans  # noqa: E402
from kickboard_robot.occupancy import OccupancyMap  # noqa: E402
from kickboard_robot.planner import Costmap, free_spot  # noqa: E402

DEFAULT_MAP = 'kickboard_world'
SCENARIO_DIR = os.path.join(HERE, 'config', 'scenarios_knu')


class GridNav:
    """작은 맵: 지도 전체를 한 격자(planner.Costmap)로 잡고 A*"""

    def __init__(self, omap, nav, lidar):
        res = max(float(nav.get('costmap_res', 0.1)), omap.res)     # 지도 해상도보다 잘게 나눌 수 없다
        self.cm = Costmap.from_occupancy(omap, res=res, inscribed=0.47, inflate=1.1)
        if nav.get('keepout_goal_clearance', -1) >= 0 and os.path.exists(lidar):
            self.cm.set_physical(OccupancyMap(lidar))          # 진입 금지 구역(인도 등)을 벽과 구분

    def dist(self, a, b):
        p = self.cm.plan(a, b, 0.0)
        if p is None:
            return None
        pts = [a] + list(p)
        return sum(math.hypot(q[0] - r[0], q[1] - r[1]) for q, r in zip(pts[:-1], pts[1:]))

    def costmap_near(self, target):
        return self.cm


class CampusNav:
    """경북대 캠퍼스 같은 큰 맵 (map_json 이 있는 맵): nav_bridge 와 같은 campus_nav.RollingCostmap.
    거리는 1 m 격자 큰 경로(길 우선) 길이, 빈 자리는 목표 주변만 잘라 만든 격자에서 찾는다"""

    def __init__(self, omap, nav, map_json):
        from kickboard_robot.campus_nav import RollingCostmap
        self.rc = RollingCostmap(omap, map_json, window_m=float(nav.get('window_m', 70.0)),
                                 res=max(float(nav.get('costmap_res', 0.25)), omap.res),
                                 inflate=float(nav.get('inflation_radius', 1.1)))
        self._from = {}

    def dist(self, a, b):
        key = (round(a[0], 2), round(a[1], 2))
        if key not in self._from:
            self._from[key] = self.rc.graph.distances_from(a)
        return self._from[key](b)

    def costmap_near(self, target):
        return self.rc.view_for(target)


def load_map(name):
    cfg = os.path.join(HERE, 'config', 'maps', name + '.yaml')
    if not os.path.exists(cfg):
        cfg = os.path.join(HERE, 'config', 'map_config.yaml')
    with open(cfg) as f:
        mc = yaml.safe_load(f)
    omap = OccupancyMap(os.path.join(HERE, 'maps', name + '.yaml'))
    nav = (mc.get('params') or {}).get('nav_bridge', {})
    if mc.get('map_json'):
        planner = CampusNav(omap, nav, os.path.join(HERE, 'maps', mc['map_json']))
    else:
        planner = GridNav(omap, nav, os.path.join(HERE, 'maps', name + '_lidar.yaml'))
    return mc, omap, planner


def check_map(name):
    mc, omap, nav = load_map(name)
    ok = True
    sp, c = mc['robot_spawn'], mc['charger']
    dock = (sp['x'], sp['y'])
    tyaw = math.radians(c['tag_pose']['yaw_deg'])
    pre = (c['tag_pose']['x'] + c['pre_dock_distance'] * math.cos(tyaw),
           c['tag_pose']['y'] + c['pre_dock_distance'] * math.sin(tyaw))
    zones = mc.get('parking_zones', []) + mc.get('charging_zones', [])
    print(f'[맵 {name}] {omap.w * omap.res:.0f} x {omap.h * omap.res:.0f} m, 주차구역 {len(zones)}곳')
    dock_cl = 0.25 if mc.get('map_json') else 0.6     # 경북대 맵: 도킹 지점이 차고 안이라 벽이 가깝다 (지도 칸 0.25 m)
    for label, p, cl in (('도킹 지점', dock, dock_cl), ('pre-dock 지점', pre, 0.9)):
        free = omap.is_free(p[0], p[1], cl)
        ok &= free
        print(f'  {"OK " if free else "NG "} {label} ({p[0]:.2f}, {p[1]:.2f}) 반경 {cl} m 빈 공간')
    for z in zones:
        if 'robot_access' in z:          # 경북대 맵: 거치대 앞 로봇 접근 지점 + 슬롯
            a = z['robot_access']
            d = nav.dist(pre, (a['x'], a['y']))
            free = omap.is_free(a['x'], a['y'], 0.5)
            good = free and d is not None
            ok &= good
            why = '' if good else (' <- 접근 지점이 막힘' if not free else ' <- 길 없음')
            print(f'  {"OK " if good else "NG "} 구역 {z["name"]}: 슬롯 {len(z.get("slots", []))}칸, '
                  f'충전소에서 {"%.0f m" % d if d is not None else "길 없음"}{why}')
            continue
        plans = edge_plans(z['name'], z['polygon'], omap,
                           (mc.get('params') or {}).get('mission_manager', {}).get('drop_clearance', 1.05))
        spots = sum(len(p['spots']) for p in plans)
        dists = [nav.dist(pre, p['robot'][:2]) for p in plans]
        reach = [d for d in dists if d is not None]
        good = bool(plans) and bool(reach)
        ok &= good
        print(f'  {"OK " if good else "NG "} 구역 {z["name"]}: 로봇 자리 {len(plans)}곳, 킥보드 자리 {spots}개, '
              f'충전소에서 {"%.0f m" % min(reach) if reach else "길 없음"}')
    return ok, (mc, omap, nav, pre)


def check_scenario(path, cache, map_name=None):
    with open(path) as f:
        sc = yaml.safe_load(f)
    name = map_name or sc.get('map') or DEFAULT_MAP
    if name not in cache:
        cache[name] = check_map(name)
    _, (mc, omap, nav, pre) = cache[name]
    print(f'[시나리오 {os.path.basename(path)}] 맵 {name} — {sc.get("name")}')
    ok = True
    nb = (mc.get('params') or {}).get('nav_bridge', {})
    kc = nb.get('keepout_goal_clearance', -1)
    for s in sc.get('scooters', []):
        x, y = float(s['x']), float(s['y'])
        if not s.get('model', True):
            print(f'  --  킥보드 {s["id"]}: 실물 없음 (확인 실패 시나리오)')
            continue
        spot = free_spot(nav.costmap_near((x, y)), (x, y), pre, 1.35, nb.get('goal_clearance', 1.2), 0.0,
                         keep_clearance=kc if kc >= 0 else None)
        d = nav.dist(pre, spot[:2]) if spot else None
        good = spot is not None and d is not None
        ok &= good
        why = '' if good else (' <- 팔이 닿는 빈 자리 없음 (벽·진입 금지 구역·장애물과 너무 가까움)' if spot is None
                               else ' <- 길 없음')
        print(f'  {"OK " if good else "NG "} 킥보드 {s["id"]} ({x:.1f}, {y:.1f})' +
              (f' 충전소에서 {d:.0f} m' if d is not None else '') + why)
    return ok


def main():
    args = sys.argv[1:]
    cache = {}
    if args and args[0] == '--all':
        paths = sorted(glob.glob(os.path.join(SCENARIO_DIR, '*.yaml')))
        if not paths:
            sys.exit(f'시나리오 없음: {SCENARIO_DIR}')
        for p in paths:
            check_scenario(p, cache)
        return
    if not args:
        print(__doc__)
        return
    cache[args[0]] = check_map(args[0])
    for sc in args[1:]:
        p = sc if os.path.isabs(sc) else os.path.join(SCENARIO_DIR, sc if sc.endswith('.yaml') else sc + '.yaml')
        if not os.path.isfile(p):
            sys.exit(f'시나리오 파일 없음: {p}')
        check_scenario(p, cache, args[0])


if __name__ == '__main__':
    main()
