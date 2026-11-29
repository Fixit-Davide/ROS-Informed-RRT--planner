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

Straight-line motion with SDF joints only: a chain of three revolute joints (an arm of length
r turning at w, a second arm of length r turning at -2w relative to it, and the body turning
at +w relative to that) moves the body along a line, center + 2 r cos(w t) along the model's
yaw, without turning it.
"""
import json
import math
import random
import sys
from pathlib import Path

random.seed(7)
HERE = Path(__file__).resolve().parent
models = []
keepout = []   # (x, y, radius): nothing static here
placed = []    # (x, y, radius) of static objects, for the spacing check
movers = []    # analytic description of every moving thing

GREY = (0.62, 0.62, 0.6)
BRICK = (0.7, 0.33, 0.25)
TREE = (0.35, 0.45, 0.25)
CRATE = (0.55, 0.42, 0.25)
BUILDING = (0.5, 0.52, 0.58)
MOVER = (0.9, 0.5, 0.1)
DOOR = (0.2, 0.45, 0.75)
FLYER = (0.85, 0.1, 0.1)


def material(rgb):
    r, g, b = rgb
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            '<specular>0.2 0.2 0.2 1</specular></material>')


def static_box(name, x, y, sx, sy, sz, rgb, yaw=0.0, z=None):
    z = sz / 2 if z is None else z
    geo = f'<box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box>'
    models.append(f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <collision name="collision"><geometry>{geo}</geometry></collision>
        <visual name="visual"><geometry>{geo}</geometry>{material(rgb)}</visual>
      </link>
    </model>""")


def static_cylinder(name, x, y, radius, height, rgb):
    geo = f'<cylinder><radius>{radius:.3f}</radius><length>{height:.3f}</length></cylinder>'
    models.append(f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {height / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry>{geo}</geometry></collision>
        <visual name="visual"><geometry>{geo}</geometry>{material(rgb)}</visual>
      </link>
    </model>""")


def link(name, pose, visual=''):
    return f"""      <link name="{name}">
        <pose>{pose}</pose>
        <gravity>false</gravity>
        <inertial><mass>1</mass><inertia><ixx>0.1</ixx><iyy>0.1</iyy><izz>0.1</izz></inertia></inertial>
{visual}      </link>"""


def joint(name, parent, child, velocity):
    return (f"""      <joint name="{name}" type="revolute">
        <parent>{parent}</parent><child>{child}</child>
        <axis><xyz>0 0 1</xyz></axis>
      </joint>""",
            f"""      <plugin filename="gz-sim-joint-controller-system" name="gz::sim::systems::JointController">
        <joint_name>{name}</joint_name>
        <initial_velocity>{velocity:.4f}</initial_velocity>
      </plugin>""")


def shape_visual(shape, rgb, z_offset):
    kind = shape['type']
    if kind == 'cylinder':
        geo = f"<cylinder><radius>{shape['radius']}</radius><length>{shape['height']}</length></cylinder>"
    elif kind == 'sphere':
        geo = f"<sphere><radius>{shape['radius']}</radius></sphere>"
    else:
        sx, sy, sz = shape['size']
        geo = f'<box><size>{sx} {sy} {sz}</size></box>'
    return (f'        <visual name="visual"><pose>0 0 {z_offset:.3f} 0 0 0</pose>'
            f'<geometry>{geo}</geometry>{material(rgb)}</visual>\n')


def line_mover(name, cx, cy, yaw_deg, amplitude, w, shape, rgb, z=0.0, keep_free=True):
    """Moves along the line through (cx, cy) at yaw: center + amplitude * cos(w t)."""
    r = amplitude / 2
    yaw = math.radians(yaw_deg)
    z_off = shape_center_z(shape)
    links = [link('base', '0 0 0 0 0 0'), link('arm', '0 0 0 0 0 0'),
             link('knee', f'{r:.3f} 0 0 0 0 0'),
             link('body', f'{2 * r:.3f} 0 0 0 0 0', shape_visual(shape, rgb, z_off))]
    j1, p1 = joint('crank', 'base', 'arm', w)
    j2, p2 = joint('knee_joint', 'arm', 'knee', -2 * w)
    j3, p3 = joint('body_joint', 'knee', 'body', w)
    models.append(f"""    <model name="{name}">
      <pose>{cx:.3f} {cy:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
{chr(10).join(links)}
      <joint name="anchor" type="fixed"><parent>world</parent><child>base</child></joint>
{j1}
{j2}
{j3}
{p1}
{p2}
{p3}
    </model>""")
    movers.append({'name': name, 'kind': 'line', 'center': [cx, cy], 'yaw': yaw,
                   'amplitude': amplitude, 'w': w, 'z': z, 'shape': shape})
    if keep_free:
        ux, uy = math.cos(yaw), math.sin(yaw)
        n = int(amplitude * 2 / 1.0) + 1
        for i in range(n + 1):
            s = -amplitude + 2 * amplitude * i / n
            keepout.append((cx + s * ux, cy + s * uy, footprint(shape) + 1.5))


def circle_mover(name, cx, cy, radius, w, shape, rgb, start_deg=0.0, z=0.0):
    """Walks the circle of radius around (cx, cy): angle start + w t."""
    start = math.radians(start_deg)
    z_off = shape_center_z(shape)
    links = [link('base', '0 0 0 0 0 0'),
             link('body', '0 0 0 0 0 0', shape_visual(shape, rgb, z_off).replace(
                 '<pose>0 0', f'<pose>{radius:.3f} 0'))]
    j1, p1 = joint('spin', 'base', 'body', w)
    models.append(f"""    <model name="{name}">
      <pose>{cx:.3f} {cy:.3f} {z:.3f} 0 0 {start:.4f}</pose>
{chr(10).join(links)}
      <joint name="anchor" type="fixed"><parent>world</parent><child>base</child></joint>
{j1}
{p1}
    </model>""")
    movers.append({'name': name, 'kind': 'circle', 'center': [cx, cy], 'radius': radius,
                   'start': start, 'w': w, 'z': z, 'shape': shape})
    keepout.append((cx, cy, radius + footprint(shape) + 1.5))


def turnstile(name, cx, cy, length, height, w, z_bottom=0.3):
    """A bar of length x 0.3 x height turning about its middle at w."""
    shape = {'type': 'box', 'size': [length, 0.3, height]}
    links = [link('base', '0 0 0 0 0 0'),
             link('bar', '0 0 0 0 0 0', shape_visual(shape, BRICK, z_bottom + height / 2))]
    j1, p1 = joint('spin', 'base', 'bar', w)
    models.append(f"""    <model name="{name}">
      <pose>{cx:.3f} {cy:.3f} 0 0 0 0</pose>
{chr(10).join(links)}
      <joint name="anchor" type="fixed"><parent>world</parent><child>base</child></joint>
{j1}
{p1}
    </model>""")
    static_cylinder(f'{name}_post', cx, cy, 0.2, z_bottom + height + 0.3, GREY)
    movers.append({'name': name, 'kind': 'turnstile', 'center': [cx, cy], 'length': length,
                   'w': w, 'z': z_bottom, 'shape': shape})
    keepout.append((cx, cy, length / 2 + 1.5))


def shape_center_z(shape):
    if shape['type'] == 'sphere':
        return 0.0
    return (shape['height'] if shape['type'] == 'cylinder' else shape['size'][2]) / 2


def footprint(shape):
    if shape['type'] in ('cylinder', 'sphere'):
        return shape['radius']
    sx, sy, _ = shape['size']
    return math.hypot(sx, sy) / 2


def free(x, y, radius, gap):
    for kx, ky, kr in keepout:
        if math.hypot(x - kx, y - ky) < kr + radius:
            return False
    for px, py, pr in placed:
        if math.hypot(x - px, y - py) < pr + radius + gap:
            return False
    return True


def scatter(region, n_tries, gap, make):
    """Try n_tries random spots in region (x0, x1, y0, y1); make(i, x, y) -> radius or None."""
    x0, x1, y0, y1 = region
    count = 0
    for i in range(n_tries):
        x, y = random.uniform(x0, x1), random.uniform(y0, y1)
        if make(count, x, y, gap):
            count += 1
    return count


# ---------------------------------------------------------------- keep-outs
# Spawn, goals of the test tour, alleys and clearings.
for gx, gy, gr in [(0, 0, 5), (40, 40, 4), (40, -40, 4), (-40, -40, 4), (-40, 40, 4)]:
    keepout.append((gx, gy, gr))
for x in range(-48, -4, 2):           # alley along y = 0 in the dense half
    keepout.append((x, 0, 2.0))
for y in range(-48, 49, 2):           # alley along x = -20
    keepout.append((-20, y, 2.0))
keepout.append((-40, -20, 5.5))       # clearing with a walker on a circle

# ---------------------------------------------------------------- moving objects
PERSON = {'type': 'cylinder', 'radius': 0.3, 'height': 1.8}
CART = {'type': 'cylinder', 'radius': 0.6, 'height': 1.2}
BALL = {'type': 'sphere', 'radius': 0.35}
# Sparse half: across the legs of the tour.
line_mover('walker_ne', 20, 20, 135, 6, 0.20, PERSON, MOVER)        # across (0,0)-(40,40)
line_mover('walker_e1', 40, 25, 0, 5, 0.25, PERSON, MOVER)          # across x = 40
circle_mover('walker_e2', 40, -15, 4, 0.25, PERSON, MOVER)          # x = 40 through its middle
line_mover('walker_e3', 40, -30, 0, 6, 0.15, PERSON, MOVER)
line_mover('walker_s1', 10, -40, 90, 6, 0.20, PERSON, MOVER)        # across y = -40
line_mover('flyer_s', 25, -40, 90, 5, 0.30, BALL, FLYER, z=2.2)     # flying across y = -40
circle_mover('cart_e', 28, 0, 5, 0.20, CART, MOVER, start_deg=90)
# Dense half: in the alleys and the clearing.
line_mover('walker_w1', -34, 0, 0, 8, 0.12, PERSON, MOVER)          # alley y = 0, across x = -40
line_mover('walker_w2', -20, 20, 90, 7, 0.15, PERSON, MOVER)        # alley x = -20
line_mover('walker_w3', -20, -36, 90, 6, 0.18, PERSON, MOVER)       # alley x = -20, near y = -40
circle_mover('walker_w4', -40, -20, 3, 0.30, PERSON, MOVER, start_deg=180)

# ---------------------------------------------------------------- obstacles that change
turnstile('turnstile_ne', 30, 30, 6.0, 3.0, 0.12)                    # on the (0,0)-(40,40) leg
turnstile('turnstile_w', -30, 30, 5.0, 3.0, 0.15)                    # on the (-40,40)-(0,0) leg

# The wall along y = 12 with two openings, each with a door sliding in front of it.
WALL_Y, WALL_H = 12.0, 5.0
openings = [(20.0, 24.0), (36.0, 40.0)]
edges = [10.0] + [v for o in openings for v in o] + [52.0]
for i in range(0, len(edges), 2):
    a, b = edges[i], edges[i + 1]
    static_box(f'wall_{i // 2}', (a + b) / 2, WALL_Y, b - a, 0.3, WALL_H, BRICK)
    for x in range(int(a), int(b) + 1, 2):
        keepout.append((x, WALL_Y, 1.5))
for k, (a, b) in enumerate(openings):
    width = b - a + 0.4
    # Closed: in front of the opening; open: in front of the wall east of it. Starts open.
    line_mover(f'door_{k}', (a + b) / 2 + width / 2, WALL_Y - 0.45, 0, width / 2, 0.08,
               {'type': 'box', 'size': [width, 0.3, 4.6]}, DOOR, keep_free=False)
    for x in range(int(a), int(b + width) + 1, 2):
        keepout.append((x, WALL_Y - 0.45, 1.8))

# ---------------------------------------------------------------- static obstacles
def building(i, x, y, gap, region):
    sx, sy = random.uniform(5, 10), random.uniform(5, 9)
    rad = math.hypot(sx, sy) / 2
    if not free(x, y, rad, gap):
        return False
    static_box(f'building_{region}{i}', x, y, sx, sy, random.uniform(6, 10), BUILDING)
    placed.append((x, y, rad))
    return True


def tree_or_crate(prefix, crate_share):
    def make(i, x, y, gap):
        if random.random() < crate_share:
            sx, sy = random.uniform(1.0, 2.5), random.uniform(1.0, 2.5)
            rad = math.hypot(sx, sy) / 2
            if not free(x, y, rad, gap):
                return False
            h = random.choice([random.uniform(1.0, 2.0), random.uniform(3.0, 8.0)])
            static_box(f'{prefix}crate_{i}', x, y, sx, sy, h, CRATE, yaw=random.uniform(0, math.pi))
        else:
            rad = random.uniform(0.15, 0.35)
            if not free(x, y, rad, gap):
                return False
            static_cylinder(f'{prefix}tree_{i}', x, y, rad, random.uniform(5, 9), TREE)
        placed.append((x, y, rad))
        return True
    return make


DENSE = (-48.0, -6.0, -48.0, 48.0)
SPARSE = (6.0, 48.0, -48.0, 48.0)
n_dense_buildings = scatter(DENSE, 60, 4.0, lambda i, x, y, g: building(i, x, y, g, 'w'))
n_dense = scatter(DENSE, 20000, 2.0, tree_or_crate('w_', 0.2))
n_sparse_buildings = scatter(SPARSE, 40, 8.0, lambda i, x, y, g: building(i, x, y, g, 'e'))
n_sparse = scatter(SPARSE, 400, 6.0, tree_or_crate('e_', 0.4))
# The strip in between: a few.
n_mid = scatter((-6.0, 6.0, -48.0, 48.0), 60, 5.0, tree_or_crate('m_', 0.3))

area_dense = (DENSE[1] - DENSE[0]) * (DENSE[3] - DENSE[2])
area_sparse = (SPARSE[1] - SPARSE[0]) * (SPARSE[3] - SPARSE[2])
summary = (f'dense: {n_dense_buildings} buildings + {n_dense} trees/crates '
           f'({area_dense / (n_dense + n_dense_buildings):.0f} m^2 each); sparse: '
           f'{n_sparse_buildings} buildings + {n_sparse} trees/crates '
           f'({area_sparse / (n_sparse + n_sparse_buildings):.0f} m^2 each); middle {n_mid}; '
           f'{len(movers)} moving / changing objects')

header = (HERE / 'worlds' / 'recovery_course.sdf').read_text()
start = header.index('<world name="recovery_course">')
light_end = header.index('</spherical_coordinates>') + len('</spherical_coordinates>')
head = header[:light_end].replace('<world name="recovery_course">', '<world name="mixed_field">')
head = head.replace('<size>100 100</size>', '<size>120 120</size>')
comment = f"""
    <!--
      mixed_field (ENU, the drone spawns at the origin), generated by ../make_mixed_field.py:
      100 m x 100 m, dense west half (x < -6), sparse east half (x > 6).
      {summary}.
      Moving objects and the turnstiles and doors are visual only: the lidar sees them, the
      physics does not. Test tour goals (ENU): (40, 40), (40, -40), (-40, -40), (-40, 40), (0, 0).
    -->
"""
out = head + comment + '\n'.join(models) + '\n  </world>\n</sdf>\n'
(HERE / 'worlds' / 'mixed_field.sdf').write_text(out)
print(summary)
if '--movers' in sys.argv:
    Path(sys.argv[sys.argv.index('--movers') + 1]).write_text(json.dumps(movers, indent=1))
