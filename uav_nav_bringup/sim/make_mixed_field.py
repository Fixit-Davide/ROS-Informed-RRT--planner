#!/usr/bin/env python3
"""Generate sim/worlds/mixed_field.sdf: a 100 m x 100 m field (ENU, the drone spawns at the
origin) with a dense west half, a sparse east half, moving objects and obstacles that change.

usage: make_mixed_field.py [--movers movers.json]
  --movers: also write the moving objects' parameters (for scripts that measure how close the
  drone came to them: positions follow from the simulation time, see mover_position()).

The world:
- dense (x < -6): trees (cylinders 5 to 9 m tall) and crates / blocks, at least 2 m apart,
  a few buildings, two alleys (y = 0 and x = -20) and two clearings kept free for movers;
- sparse (x > 6): a few buildings, trees and crates at least 6 m apart, and a wall 5 m tall
  along y = 12 from x = 10 to the east edge, with two 4 m door openings;
- moving objects, visual only (the lidar sees them, the physics does not, so a near miss is
  measured, not crashed into): people-sized cylinders walking straight lines or circles at
  0.9 to 1.5 m/s, one cart, and one object flying at 2.2 m across the south of the field;
- obstacles that change, also visual only: two turnstiles (6 m and 5 m bars turning slowly,
  too large to be tracked as moving objects: the map has to clear where they were) and the
  two sliding doors, which open and close the wall's openings once every ~80 s.

The SDF parts (and how the moving objects move) are in sdf_parts.py.
"""

import json
import random
import sys
from pathlib import Path

from sdf_parts import (BALL, BRICK, CART, DOOR, FLYER, MOVER, PERSON, World)

random.seed(7)
HERE = Path(__file__).resolve().parent
w = World()

# ---------------------------------------------------------------- keep-outs
# Spawn, goals of the test tour, alleys and clearings.
for gx, gy, gr in [(0, 0, 5), (40, 40, 4), (40, -40, 4), (-40, -40, 4), (-40, 40, 4)]:
    w.keepout.append((gx, gy, gr))
for x in range(-48, -4, 2):           # alley along y = 0 in the dense half
    w.keepout.append((x, 0, 2.0))
for y in range(-48, 49, 2):           # alley along x = -20
    w.keepout.append((-20, y, 2.0))
w.keepout.append((-40, -20, 5.5))     # clearing with a walker on a circle

# ---------------------------------------------------------------- moving objects
# Sparse half: across the legs of the tour.
w.line_mover('walker_ne', 20, 20, 135, 6, 0.20, PERSON, MOVER)      # across (0,0)-(40,40)
w.line_mover('walker_e1', 40, 25, 0, 5, 0.25, PERSON, MOVER)        # across x = 40
w.circle_mover('walker_e2', 40, -15, 4, 0.25, PERSON, MOVER)        # x = 40 through its middle
w.line_mover('walker_e3', 40, -30, 0, 6, 0.15, PERSON, MOVER)
w.line_mover('walker_s1', 10, -40, 90, 6, 0.20, PERSON, MOVER)      # across y = -40
w.line_mover('flyer_s', 25, -40, 90, 5, 0.30, BALL, FLYER, z=2.2)   # flying across y = -40
w.circle_mover('cart_e', 28, 0, 5, 0.20, CART, MOVER, start_deg=90)
# Dense half: in the alleys and the clearing.
w.line_mover('walker_w1', -34, 0, 0, 8, 0.12, PERSON, MOVER)        # alley y = 0, across x = -40
w.line_mover('walker_w2', -20, 20, 90, 7, 0.15, PERSON, MOVER)      # alley x = -20
w.line_mover('walker_w3', -20, -36, 90, 6, 0.18, PERSON, MOVER)     # alley x = -20, near y = -40
w.circle_mover('walker_w4', -40, -20, 3, 0.30, PERSON, MOVER, start_deg=180)

# ---------------------------------------------------------------- obstacles that change
w.turnstile('turnstile_ne', 30, 30, 6.0, 3.0, 0.12)                  # on the (0,0)-(40,40) leg
w.turnstile('turnstile_w', -30, 30, 5.0, 3.0, 0.15)                  # on the (-40,40)-(0,0) leg

# The wall along y = 12 with two openings, each with a door sliding in front of it.
WALL_Y, WALL_H = 12.0, 5.0
openings = [(20.0, 24.0), (36.0, 40.0)]
edges = [10.0] + [v for o in openings for v in o] + [52.0]
for i in range(0, len(edges), 2):
    a, b = edges[i], edges[i + 1]
    w.static_box(f'wall_{i // 2}', (a + b) / 2, WALL_Y, b - a, 0.3, WALL_H, BRICK)
    for x in range(int(a), int(b) + 1, 2):
        w.keepout.append((x, WALL_Y, 1.5))
for k, (a, b) in enumerate(openings):
    width = b - a + 0.4
    # Closed: in front of the opening; open: in front of the wall east of it. Starts open.
    w.line_mover(f'door_{k}', (a + b) / 2 + width / 2, WALL_Y - 0.45, 0, width / 2, 0.08,
                 {'type': 'box', 'size': [width, 0.3, 4.6]}, DOOR, keep_free=False)
    for x in range(int(a), int(b + width) + 1, 2):
        w.keepout.append((x, WALL_Y - 0.45, 1.8))

# ---------------------------------------------------------------- static obstacles
DENSE = (-48.0, -6.0, -48.0, 48.0)
SPARSE = (6.0, 48.0, -48.0, 48.0)
n_dense_buildings = w.scatter(DENSE, 60, 4.0, lambda i, x, y, g: w.building(f'building_w{i}', x, y, g))
n_dense = w.scatter(DENSE, 20000, 2.0, w.tree_or_crate('w_', 0.2))
n_sparse_buildings = w.scatter(SPARSE, 40, 8.0, lambda i, x, y, g: w.building(f'building_e{i}', x, y, g))
n_sparse = w.scatter(SPARSE, 400, 6.0, w.tree_or_crate('e_', 0.4))
# The strip in between: a few.
n_mid = w.scatter((-6.0, 6.0, -48.0, 48.0), 60, 5.0, w.tree_or_crate('m_', 0.3))

area_dense = (DENSE[1] - DENSE[0]) * (DENSE[3] - DENSE[2])
area_sparse = (SPARSE[1] - SPARSE[0]) * (SPARSE[3] - SPARSE[2])
summary = (f'dense: {n_dense_buildings} buildings + {n_dense} trees/crates '
           f'({area_dense / (n_dense + n_dense_buildings):.0f} m^2 each); sparse: '
           f'{n_sparse_buildings} buildings + {n_sparse} trees/crates '
           f'({area_sparse / (n_sparse + n_sparse_buildings):.0f} m^2 each); middle {n_mid}; '
           f'{len(w.movers)} moving / changing objects')

comment = f"""
    <!--
      mixed_field (ENU, the drone spawns at the origin), generated by ../make_mixed_field.py:
      100 m x 100 m, dense west half (x < -6), sparse east half (x > 6).
      {summary}.
      Moving objects and the turnstiles and doors are visual only: the lidar sees them, the
      physics does not. Test tour goals (ENU): (40, 40), (40, -40), (-40, -40), (-40, 40), (0, 0).
    -->
"""
(HERE / 'worlds' / 'mixed_field.sdf').write_text(w.sdf('mixed_field', comment))
print(summary)
if '--movers' in sys.argv:
    Path(sys.argv[sys.argv.index('--movers') + 1]).write_text(json.dumps(w.movers, indent=1))
