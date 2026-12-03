#!/usr/bin/env python3
"""Fly a tour and measure it: per leg the result, sim time, distance flown, top speed, and how
close the drone came to every static obstacle and every moving object of the world.

usage: bench.py WORLD [--goals x,y,z ...] [--leg-timeout S] [--trace FILE]
  WORLD: a world's .json from make_dynamic_field.py (tour, obstacles, movers), or any .sdf
         (static boxes and cylinders only, no movers; --goals needed).
  --goals: ENU goals in the world frame (Gazebo's), instead of the JSON's tour.
Prints one JSON line per leg and one for the run ({"run": ...}).

Clearance: from the drone's centre to the surface of an obstacle (moving ones where they are at
that sim time). A contact is an episode below CONTACT (0.35 m: the x500's arms and propellers
reach about that far from its centre), a near miss one below NEAR (0.7 m). Only while
airborne (0.8 m up) for obstacles; moving objects are visual only in the generated worlds, so a
contact is measured, not crashed into.

Frames: Gazebo is ENU with the drone spawned at the origin; PX4's odometry is NED from where
the x500's base_link spawned, 0.24 m above the ground; the stack's map frame is NWU
(map x = ENU y, map y = -ENU x).
"""
import argparse
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import rclpy
from nav2_msgs.action import NavigateToPose
from px4_msgs.msg import VehicleOdometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from sdf_parts import mover_position  # noqa: E402

CONTACT, NEAR = 0.35, 0.7
SPAWN_Z = 0.24
AIRBORNE = 0.8


def statics_from_sdf(path):
    """Static boxes and cylinders of an SDF world (yaw-only poses), as in the JSON."""
    out = []

    def pose(el):
        return [float(v) for v in (el.findtext('pose') or '0 0 0 0 0 0').split()]

    def rot(p, a):
        return (p[0] * math.cos(a) - p[1] * math.sin(a), p[0] * math.sin(a) + p[1] * math.cos(a),
                p[2])
    for m in ET.parse(path).getroot().iter('model'):
        if m.get('name') == 'ground_plane' or (m.findtext('static') or '').strip() != 'true':
            continue
        mp = pose(m)
        for link in m.iter('link'):
            lp = pose(link)
            for col in link.iter('collision'):
                cp = pose(col)
                ll, cc = rot(lp, mp[5]), rot(cp, mp[5] + lp[5])
                c = [mp[i] + ll[i] + cc[i] for i in range(3)]
                g = col.find('geometry')
                if g.find('box') is not None:
                    size = [float(v) for v in g.find('box').findtext('size').split()]
                    out.append({'name': m.get('name'), 'type': 'box', 'center': c,
                                'yaw': mp[5] + lp[5] + cp[5], 'size': size})
                elif g.find('cylinder') is not None:
                    cyl = g.find('cylinder')
                    out.append({'name': m.get('name'), 'type': 'cylinder', 'center': c,
                                'radius': float(cyl.findtext('radius')),
                                'height': float(cyl.findtext('length'))})
    return out


def box_distance(p, c, yaw, size):
    dx, dy, dz = p[0] - c[0], p[1] - c[1], p[2] - c[2]
    lx = dx * math.cos(yaw) + dy * math.sin(yaw)
    ly = -dx * math.sin(yaw) + dy * math.cos(yaw)
    q = (max(abs(lx) - size[0] / 2, 0.0), max(abs(ly) - size[1] / 2, 0.0),
         max(abs(dz) - size[2] / 2, 0.0))
    return math.sqrt(q[0] ** 2 + q[1] ** 2 + q[2] ** 2)


def cylinder_distance(p, c, radius, height):
    return math.hypot(max(math.hypot(p[0] - c[0], p[1] - c[1]) - radius, 0.0),
                      max(abs(p[2] - c[2]) - height / 2, 0.0))


def static_distance(p, s):
    if s['type'] == 'box':
        return box_distance(p, s['center'], s['yaw'], s['size'])
    return cylinder_distance(p, s['center'], s['radius'], s['height'])


def mover_distance(p, m, t):
    x, y, yaw = mover_position(m, t)
    shape = m['shape']
    if shape['type'] == 'sphere':
        return max(math.dist(p, (x, y, m['z'])) - shape['radius'], 0.0)
    if shape['type'] == 'cylinder':
        h = shape['height']
        return cylinder_distance(p, (x, y, m['z'] + h / 2), shape['radius'], h)
    sx, sy, sz = shape['size']
    if m['kind'] == 'turnstile':
        return box_distance(p, (x, y, m['z'] + sz / 2), yaw, shape['size'])
    return box_distance(p, (x, y, m['z'] + sz / 2), m['yaw'], shape['size'])


class Episodes:
    """Counts the times a value drops below a threshold (with 0.1 m hysteresis)."""

    def __init__(self, threshold):
        self.threshold, self.inside, self.count = threshold, False, 0

    def update(self, value):
        if not self.inside and value < self.threshold:
            self.inside, self.count = True, self.count + 1
        elif self.inside and value > self.threshold + 0.1:
            self.inside = False


class Bench(Node):
    def __init__(self, statics, movers, trace):
        super().__init__('bench')
        self.statics, self.movers = statics, movers
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.create_subscription(VehicleOdometry, '/fmu/out/vehicle_odometry', self.odom,
                                 qos_profile_sensor_data)
        self.create_subscription(Clock, '/clock', self.clock, 10)
        self.t = None
        self.leg = None
        self.last = None
        self.trace = open(trace, 'w') if trace else None
        if self.trace:
            self.trace.write('t,x,y,z,speed,mover_clear,mover,static_clear,static\n')

    def clock(self, msg):
        self.t = msg.clock.sec + 1e-9 * msg.clock.nanosec

    def odom(self, msg):
        if self.leg is None or self.t is None:
            return
        n, e, d = (float(v) for v in msg.position)
        p = (e, n, -d + SPAWN_Z)
        speed = math.hypot(float(msg.velocity[0]), float(msg.velocity[1]))
        L = self.leg
        if self.last is not None:
            L['distance_m'] += math.dist(p, self.last)
        self.last = p
        L['vmax'] = max(L['vmax'], speed)
        if p[2] < AIRBORNE:
            return
        sc, sn = min(((static_distance(p, s), s['name']) for s in self.statics),
                     default=(1e9, None))
        mc, mn = min(((mover_distance(p, m, self.t), m['name']) for m in self.movers),
                     default=(1e9, None))
        if sc < L['static_clear']:
            L['static_clear'], L['static_near'] = sc, sn
        if mc < L['mover_clear']:
            L['mover_clear'], L['mover_near'], L['speed_then'] = mc, mn, speed
        for ep, v in ((L['_mc'], mc), (L['_mn'], mc), (L['_sc'], sc), (L['_sn'], sc)):
            ep.update(v)
        if self.trace:
            self.trace.write(f'{self.t:.2f},{p[0]:.2f},{p[1]:.2f},{p[2]:.2f},{speed:.2f},'
                             f'{mc:.2f},{mn},{sc:.2f},{sn}\n')

    def fly(self, goal_enu, timeout):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        # ENU (Gazebo) to NWU (map); the map frame starts at base_link as spawned.
        x, y, z = goal_enu
        goal.pose.pose.position.x, goal.pose.pose.position.y = y, -x
        goal.pose.pose.position.z = z - SPAWN_Z
        goal.pose.pose.orientation.w = 1.0
        self.leg = {'distance_m': 0.0, 'vmax': 0.0, 'static_clear': 1e9, 'static_near': None,
                    'mover_clear': 1e9, 'mover_near': None, 'speed_then': None,
                    '_mc': Episodes(CONTACT), '_mn': Episodes(NEAR), '_sc': Episodes(CONTACT),
                    '_sn': Episodes(NEAR)}
        t0 = self.t
        f = self.nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f)
        status = 'rejected'
        if f.result() is not None and f.result().accepted:
            r = f.result().get_result_async()
            while not r.done() and self.t - t0 < timeout:
                rclpy.spin_once(self, timeout_sec=0.05)
            status = {4: 'reached', 5: 'canceled', 6: 'aborted'}.get(
                r.result().status, r.result().status) if r.done() else 'timeout'
            if not r.done():
                f.result().cancel_goal_async()
        L, self.leg = self.leg, None
        out = {'goal_enu': list(goal_enu), 'status': status, 'time_s': round(self.t - t0, 1),
               'distance_m': round(L['distance_m'], 1), 'vmax': round(L['vmax'], 2),
               'mover_clear_m': round(L['mover_clear'], 2), 'mover_near': L['mover_near'],
               'speed_then': None if L['speed_then'] is None else round(L['speed_then'], 2),
               'static_clear_m': round(L['static_clear'], 2), 'static_near': L['static_near'],
               'mover_contacts': L['_mc'].count, 'mover_near_misses': L['_mn'].count,
               'static_contacts': L['_sc'].count, 'static_near_misses': L['_sn'].count}
        for _ in range(20):
            rclpy.spin_once(self, timeout_sec=0.05)
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('world')
    ap.add_argument('--goals', nargs='*')
    ap.add_argument('--leg-timeout', type=float, default=150.0)
    ap.add_argument('--trace')
    a = ap.parse_args()
    if a.world.endswith('.json'):
        w = json.loads(Path(a.world).read_text())
        statics, movers, tour = w['statics'], w['movers'], w['tour_enu']
    else:
        statics, movers, tour = statics_from_sdf(a.world), [], []
    if a.goals:
        tour = [[float(v) for v in g.split(',')] for g in a.goals]
    if not tour:
        sys.exit('no goals: give --goals with an SDF world')
    rclpy.init()
    node = Bench(statics, movers, a.trace)
    node.nav.wait_for_server()
    while node.t is None:
        rclpy.spin_once(node, timeout_sec=0.1)
    legs = []
    for g in tour:
        legs.append(node.fly(g, a.leg_timeout))
        print(json.dumps(legs[-1]), flush=True)
    run = {'legs': len(legs), 'reached': sum(L['status'] == 'reached' for L in legs),
           'time_s': round(sum(L['time_s'] for L in legs), 1),
           'distance_m': round(sum(L['distance_m'] for L in legs), 1),
           'mover_clear_m': min(L['mover_clear_m'] for L in legs),
           'static_clear_m': min(L['static_clear_m'] for L in legs)}
    for k in ('mover_contacts', 'mover_near_misses', 'static_contacts', 'static_near_misses'):
        run[k] = sum(L[k] for L in legs)
    print(json.dumps({'run': run}), flush=True)
    if node.trace:
        node.trace.close()


main()
