#!/usr/bin/env python3
"""precise 도킹 오프라인 몬테카를로 평가 (ROS 없이).

dock_controller 의 precise ALIGN 루프를 그대로 옮겨 돌린다.
- 제어: collector_logic.dock_step (실제 코드 import), motion.car_limit
- 차체: fake_base.integrate 와 같은 식 (뒤축 기준 자전거 모델, rclpy 없이 다시 씀)
- 태그: sim_tag_detector 와 같은 가시 조건(거리 0.12~3 m, 시야 62.2°, 비스듬함 70°)과 잡음(σ 2 cm / 2°), 10 Hz
- 시작: pre-dock 자세에 nav 도착 오차를 더한 곳 (앞뒤 ±0.08 m, 옆 ±lat, 방향 ±yaw)
- 성공: 최종 위치 오차 <= 5 cm, 방향 <= 5° (PRD 기준)

사용: python3 tools/eval_precise_dock.py [--n 500] [--lat 0.15] [--yaw 8] [--slip 0.0] [--timeout 40] [--seed 1]
주의: 경북대 맵은 pre-dock 4.44 m -> dock 1.14 m (3.3 m) 를 0.08 m/s 로 가므로 기본 40 s 로는 거의 다 시간 초과.
결과는 "오프라인 시뮬레이션" 수치다. Gazebo 물리(바퀴 미끄러짐, 오도메트리 드리프트)는 --slip 으로만 흉내 낸다.
"""
import argparse
import math
import os
import random
import statistics
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'src', 'kickboard_robot'))

import yaml  # noqa: E402

from kickboard_robot.collector_logic import dock_step, dock_errors  # noqa: E402
from kickboard_robot.motion import car_limit, to_rear, from_rear, wrap  # noqa: E402

DT = 0.05                  # dock_controller 루프 주기 (sleep_sim 0.05)
DET_DT = 0.1               # sim_tag_detector 10 Hz
FRESH = 0.6                # dock_controller.fresh(): 0.6 s 넘은 검출은 버림
CAM_X = 0.9125             # robot_params.yaml sim_tag_detector camera_offset_x


def integrate(x, y, th, v, w, dt):
    """fake_base.integrate 와 같은 식"""
    rx, ry, _ = to_rear((x, y, th))
    mid = th + 0.5 * w * dt
    return from_rear((rx + v * math.cos(mid) * dt, ry + v * math.sin(mid) * dt, th + w * dt))


def detect(pose, tag, rng):
    cam = (pose[0] + CAM_X * math.cos(pose[2]), pose[1] + CAM_X * math.sin(pose[2]), pose[2])
    vx, vy = cam[0] - tag[0], cam[1] - tag[1]
    d = math.hypot(vx, vy)
    if not 0.12 <= d <= 3.0:
        return None
    view = abs(wrap(math.atan2(vy, vx) - tag[2]))
    bearing = abs(wrap(math.atan2(-vy, -vx) - cam[2]))
    if view > math.radians(70) or bearing > math.radians(62.2 / 2):
        return None
    return (tag[0] + rng.gauss(0, 0.02), tag[1] + rng.gauss(0, 0.02), tag[2] + rng.gauss(0, math.radians(2.0)))


def run_once(tag, dock, pre, dist, start, rng, slip, tag_wait=5.0, timeout=40.0):
    """dock_controller._execute 의 precise 분기 (ALIGN) 한 번. -> (ok, 위치오차, 방향오차°, 시간, 뒤로빼기 횟수)"""
    pose = start
    t = 0.0
    det, det_t, next_det = None, -1e9, 0.0

    def step_time(v, w):
        nonlocal pose, t, det, det_t, next_det
        v, w = car_limit(v, w)
        if slip:
            v *= 1 + rng.gauss(0, slip)
            w *= 1 + rng.gauss(0, slip)
        pose = integrate(*pose, v, w, DT)
        t += DT
        if t >= next_det:
            next_det += DET_DT
            d = detect(pose, tag, rng)
            if d is not None:
                det, det_t = d, t

    def fresh():
        return det if det is not None and t - det_t < FRESH else None

    while fresh() is None and t < tag_wait:          # 태그 대기 (서 있음)
        step_time(0.0, 0.0)
    goal, smooth, locked, backs = dock, None, False, 0
    t0 = t
    while True:
        if t - t0 > timeout:
            pe = math.hypot(goal[0] - pose[0], goal[1] - pose[1])
            break
        if not locked and math.hypot(goal[0] - pose[0], goal[1] - pose[1]) < 0.10:
            locked = True
        d = None if locked else fresh()
        if d is not None:
            raw = (d[0] + dist * math.cos(d[2]), d[1] + dist * math.sin(d[2]), d[2])
            if smooth is None:
                smooth = raw
            else:
                a = 0.15
                smooth = (smooth[0] + a * (raw[0] - smooth[0]), smooth[1] + a * (raw[1] - smooth[1]),
                          smooth[2] + a * wrap(raw[2] - smooth[2]))
            goal = (smooth[0], smooth[1], smooth[2] + math.pi)
        v, w, ok = dock_step(pose, goal, v_max=0.08)
        if ok and (abs(dock_errors(pose, goal)[1]) > 0.05 or abs(dock_errors(pose, goal)[2]) > math.radians(5.0)):
            backs += 1
            tb = t
            while t - tb < 20.0:
                v, w, out = dock_step(pose, goal, -1.5, v_max=0.15)
                if out:
                    break
                step_time(v, w)
            continue
        if ok:
            break
        step_time(v, w)
    # 판정은 "실제" 도킹 자세(설정값) 기준
    pe = math.hypot(dock[0] - pose[0], dock[1] - pose[1])
    ye = math.degrees(abs(wrap(dock[2] - pose[2])))
    return pe <= 0.05 and ye <= 5.0, pe, ye, t, backs


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--n', type=int, default=500)
    ap.add_argument('--lat', type=float, default=0.15, help='시작 옆 오차 최대 (m)')
    ap.add_argument('--yaw', type=float, default=8.0, help='시작 방향 오차 최대 (deg)')
    ap.add_argument('--slip', type=float, default=0.0, help='명령 대비 실제 v,w 상대 잡음 σ')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--timeout', type=float, default=40.0, help='dock_controller align_timeout_sec (기본 40)')
    ap.add_argument('--map', default=os.path.join(ROOT, 'src', 'kickboard_sim', 'config', 'maps', 'knu_campus_flat.yaml'))
    a = ap.parse_args()
    with open(a.map) as f:
        c = yaml.safe_load(f)['charger']
    tyaw = math.radians(c['tag_pose']['yaw_deg'])
    tag = (c['tag_pose']['x'], c['tag_pose']['y'], tyaw)
    dist = c['dock_distance']
    dock = (tag[0] + dist * math.cos(tyaw), tag[1] + dist * math.sin(tyaw), tyaw + math.pi)
    pd = c['pre_dock_distance']
    pre = (tag[0] + pd * math.cos(tyaw), tag[1] + pd * math.sin(tyaw), tyaw + math.pi)
    rng = random.Random(a.seed)
    res = []
    for _ in range(a.n):
        da, dl, dy = rng.uniform(-0.08, 0.08), rng.uniform(-a.lat, a.lat), math.radians(rng.uniform(-a.yaw, a.yaw))
        c0, s0 = math.cos(pre[2]), math.sin(pre[2])
        start = (pre[0] + c0 * da - s0 * dl, pre[1] + s0 * da + c0 * dl, pre[2] + dy)
        res.append(run_once(tag, dock, pre, dist, start, rng, a.slip, timeout=a.timeout))
    ok = [r for r in res if r[0]]
    pe = [r[1] * 100 for r in res]
    ye = [r[2] for r in res]
    ts = [r[3] for r in res]
    print(f'조건: 시작 옆 ±{a.lat:.2f} m, 방향 ±{a.yaw:.0f}°, slip σ {a.slip:.2f}, timeout {a.timeout:.0f} s, n={a.n}')
    print(f'성공 {len(ok)}/{a.n} = {100 * len(ok) / a.n:.1f} %  (기준 5 cm / 5°)')
    print(f'위치 오차 cm: 평균 {statistics.mean(pe):.2f}, 95% {sorted(pe)[int(0.95 * len(pe)) - 1]:.2f}, 최대 {max(pe):.2f}')
    print(f'방향 오차 °: 평균 {statistics.mean(ye):.2f}, 95% {sorted(ye)[int(0.95 * len(ye)) - 1]:.2f}, 최대 {max(ye):.2f}')
    print(f'시간 s: 평균 {statistics.mean(ts):.1f}, 최대 {max(ts):.1f}; 뒤로 빼고 재시도한 회차 {sum(1 for r in res if r[4])}')


if __name__ == '__main__':
    main()
