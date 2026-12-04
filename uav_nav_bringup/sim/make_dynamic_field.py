#!/usr/bin/env python3
"""Generate sim/worlds/<name>.sdf and <name>.json: a square field (ENU, the drone spawns at the
origin) where most of what is in the way moves, for benchmarks of the avoidance of moving
objects (sim/bench/).

usage: make_dynamic_field.py [--seed N] [--name NAME] [--corner C]
       defaults: 1, dynamic_field, 14

The tour: (C, C), (-C, C), (-C, -C), (C, -C), (0, 0) at 2 m (ENU): the four sides of a square
and back to the middle, about 124 m with C = 14 (a 36 m field) and 80 m with C = 9 (a 26 m
field: dynamic_compact_N, the benchmark suite's worlds). The moving objects are placed along
the legs, so a smaller square has as many of them in the way, with less flying in between.
Around it, drawn from the seed:
- people-sized walkers crossing each leg (0.8 to 1.5 m/s at the leg), and walking along two of
  the legs, head-on or from behind;
- walkers on circles next to the legs, and a cart;
- slow walkers (0.15 to 0.25 m/s at most): slower than the perception's 0.3 m/s, so they are
  mapped as static obstacles that then move away;
- balls flying across the legs at 1.6 to 2.4 m (the drone flies at 2 m), 1 to 2 m/s, one on
  a circle;
- static trees, crates and two short walls, sparse, so the moving objects are what the drone
  has to avoid.
Moving objects are visual only: the lidar sees them, the physics does not, so a near miss is
measured, not crashed into. Speeds are at their fastest: a line mover's speed is
amplitude * w * |sin(w t)|, so it slows down at the ends of its line.

The JSON has the tour, every static obstacle and every mover (sdf_parts.mover_position gives
where one is at a simulation time): sim/bench/bench.py measures against it.
"""
import argparse
import json
import math
import random
from pathlib import Path

from sdf_parts import BALL, BRICK, CART, FLYER, MOVER, PERSON, SLOW, World

parser = argparse.ArgumentParser()
parser.add_argument('--seed', type=int, default=1)
parser.add_argument('--name', default='dynamic_field')
parser.add_argument('--corner', type=float, default=14.0)
args = parser.parse_args()
random.seed(args.seed)
HERE = Path(__file__).resolve().parent
w = World()

C = args.corner        # tour corners
HALF = C + 4.0         # field: -HALF..HALF in x and y
ALT = 2.0
TOUR = [(C, C), (-C, C), (-C, -C), (C, -C), (0.0, 0.0)]
LEGS = [((0.0, 0.0), TOUR[0])] + [(TOUR[i], TOUR[i + 1]) for i in range(len(TOUR) - 1)]

for gx, gy in [(0.0, 0.0)] + TOUR:
    w.keepout.append((gx, gy, 3.0))


def leg_point(leg, f, offset=0.0):
    """Point at fraction f along leg, offset metres to its left; and the leg's heading [deg]."""
    (x0, y0), (x1, y1) = leg
    h = math.atan2(y1 - y0, x1 - x0)
    return (x0 + f * (x1 - x0) - offset * math.sin(h),
            y0 + f * (y1 - y0) + offset * math.cos(h), math.degrees(h))


def line(name, x, y, yaw_deg, amplitude, speed, shape, rgb, z=0.0):
    """A line mover whose fastest speed (amplitude * w) is speed."""
    w.line_mover(name, x, y, yaw_deg, amplitude, speed / amplitude, shape, rgb, z=z)


counts = {}


def count(kind):
    counts[kind] = counts.get(kind, 0) + 1
    return counts[kind]


# ---------------------------------------------------------------- moving objects
for k, leg in enumerate(LEGS[1:]):            # the square's sides
    # Two walkers crossing it.
    for f in (random.uniform(0.2, 0.4), random.uniform(0.6, 0.8)):
        x, y, h = leg_point(leg, f)
        line(f'cross_{k}_{count("cross")}', x, y, h + 90 + random.uniform(-25, 25),
             random.uniform(3.5, 5.0), random.uniform(0.8, 1.5), PERSON, MOVER)
    # A ball flying across it at about the drone's height.
    x, y, h = leg_point(leg, random.uniform(0.4, 0.6))
    line(f'ball_{k}', x, y, h + 90 + random.uniform(-30, 30), random.uniform(3.0, 5.0),
         random.uniform(1.0, 2.0), BALL, FLYER, z=random.uniform(1.6, 2.4))
    # A slow walker across it, a little off the others.
    x, y, h = leg_point(leg, random.choice([0.1, 0.5, 0.9]) + random.uniform(-0.05, 0.05))
    line(f'slow_{k}', x, y, h + 90, random.uniform(2.0, 3.0), random.uniform(0.15, 0.25),
         PERSON, SLOW)
# Walking along two of the sides (head-on or from behind, depending on when the drone comes).
for k in (0, 2):
    x, y, h = leg_point(LEGS[1 + k], 0.5, offset=random.uniform(-0.5, 0.5))
    line(f'along_{k}', x, y, h, random.uniform(5.0, 7.0), random.uniform(1.0, 1.4), PERSON, MOVER)
# The diagonal legs: a walker and a ball across each.
for k, leg in ((4, LEGS[0]), (5, LEGS[4])):
    x, y, h = leg_point(leg, random.uniform(0.4, 0.6))
    line(f'cross_d{k}', x, y, h + 90, random.uniform(3.5, 5.0), random.uniform(0.8, 1.5),
         PERSON, MOVER)
    x, y, h = leg_point(leg, random.uniform(0.25, 0.35))
    line(f'ball_d{k}', x, y, h + 90 + random.uniform(-30, 30), random.uniform(3.0, 4.0),
         random.uniform(1.0, 2.0), BALL, FLYER, z=random.uniform(1.6, 2.4))
# On circles next to the legs, cutting across them.
for k in range(3):
    leg = LEGS[1 + random.randrange(4)]
    r = random.uniform(2.5, 3.5)
    x, y, _ = leg_point(leg, random.uniform(0.3, 0.7), offset=random.choice([-1, 1]) * r * 0.6)
    w.circle_mover(f'circle_{k}', x, y, r, random.uniform(0.8, 1.2) / r, PERSON, MOVER,
                   start_deg=random.uniform(0, 360))
x, y, _ = leg_point(LEGS[0], 0.5, offset=-4.0)
w.circle_mover('cart', x, y, 3.5, 1.0 / 3.5, CART, MOVER, start_deg=random.uniform(0, 360))
x, y, _ = leg_point(LEGS[3], 0.5, offset=3.0)
w.circle_mover('ball_circle', x, y, 3.0, 1.5 / 3.0, BALL, FLYER, start_deg=random.uniform(0, 360),
               z=random.uniform(1.8, 2.2))

# ---------------------------------------------------------------- static obstacles
# Two short walls, off the legs, 5 m tall.
for k, (x, y, yaw) in enumerate([(7.0 * C / 14, -4.0 * C / 14, 0.3), (-6.0 * C / 14, 6.0 * C / 14, -0.4)]):
    w.static_box(f'wall_{k}', x, y, 6.0, 0.3, 5.0, BRICK, yaw=yaw)
    w.placed.append((x, y, 3.2))
n_static = w.scatter((-HALF, HALF, -HALF, HALF), 300, 3.5, w.tree_or_crate('s_', 0.4))

n_movers = len(w.movers)
n_slow = sum(m['name'].startswith('slow') for m in w.movers)
n_flying = sum(m['shape']['type'] == 'sphere' for m in w.movers)
summary = (f'seed {args.seed}: {n_movers} moving objects ({n_flying} flying, {n_slow} slow), '
           f'{n_static} trees / crates, 2 walls')
comment = f"""
    <!--
      {args.name} (ENU, the drone spawns at the origin), generated by ../make_dynamic_field.py:
      {2 * HALF:g} m x {2 * HALF:g} m, {summary}.
      Moving objects are visual only: the lidar sees them, the physics does not.
      Test tour (ENU, 2 m): {', '.join(f'({x:g}, {y:g})' for x, y in TOUR)}.
    -->
"""
(HERE / 'worlds' / f'{args.name}.sdf').write_text(w.sdf(args.name, comment, ground_size=round(2 * HALF + 24)))
(HERE / 'worlds' / f'{args.name}.json').write_text(json.dumps(
    {'seed': args.seed, 'tour_enu': [[x, y, ALT] for x, y in TOUR], 'statics': w.statics,
     'movers': w.movers}, indent=1))
print(summary)
