"""Building blocks of the generated test worlds (make_mixed_field.py, make_dynamic_field.py).

A World collects SDF model strings and, for the measuring scripts, an analytic description of
everything in it:
- static boxes and cylinders (with collisions: the drone can hit them);
- moving objects, visual only (the lidar sees them, the physics does not, so a near miss is
  measured, not crashed into), with a motion that follows from the simulation time alone:
  line:      center + amplitude * cos(w t) along yaw (a chain of three revolute joints at w,
             -2w and +w moves the body along a line without turning it);
  circle:    center + radius * (cos(start + w t), sin(start + w t));
  turnstile: a bar turning about its middle at w.
mover_position() gives where a moving object is at simulation time t.
"""
import math
import random

GREY = (0.62, 0.62, 0.6)
BRICK = (0.7, 0.33, 0.25)
TREE = (0.35, 0.45, 0.25)
CRATE = (0.55, 0.42, 0.25)
BUILDING = (0.5, 0.52, 0.58)
MOVER = (0.9, 0.5, 0.1)
SLOW = (0.85, 0.75, 0.2)
DOOR = (0.2, 0.45, 0.75)
FLYER = (0.85, 0.1, 0.1)

PERSON = {'type': 'cylinder', 'radius': 0.3, 'height': 1.8}
CART = {'type': 'cylinder', 'radius': 0.6, 'height': 1.2}
BALL = {'type': 'sphere', 'radius': 0.35}


def material(rgb):
    r, g, b = rgb
    return (f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
            '<specular>0.2 0.2 0.2 1</specular></material>')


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


def shape_center_z(shape):
    if shape['type'] == 'sphere':
        return 0.0
    return (shape['height'] if shape['type'] == 'cylinder' else shape['size'][2]) / 2


def footprint(shape):
    if shape['type'] in ('cylinder', 'sphere'):
        return shape['radius']
    sx, sy, _ = shape['size']
    return math.hypot(sx, sy) / 2


def mover_position(m, t):
    """(x, y, yaw) of a moving object's body at simulation time t (ENU, world frame)."""
    cx, cy = m['center']
    if m['kind'] == 'line':
        s = m['amplitude'] * math.cos(m['w'] * t)
        return cx + s * math.cos(m['yaw']), cy + s * math.sin(m['yaw']), m['yaw']
    if m['kind'] == 'circle':
        a = m['start'] + m['w'] * t
        return cx + m['radius'] * math.cos(a), cy + m['radius'] * math.sin(a), a
    return cx, cy, m['w'] * t   # turnstile: the bar turns about the center


class World:
    """Models of one world plus what the measuring scripts need to know about them."""

    def __init__(self):
        self.models = []
        self.keepout = []   # (x, y, radius): nothing static here
        self.placed = []    # (x, y, radius) of static objects, for the spacing check
        self.movers = []    # analytic description of every moving thing
        self.statics = []   # analytic description of every static obstacle

    def static_box(self, name, x, y, sx, sy, sz, rgb, yaw=0.0, z=None):
        z = sz / 2 if z is None else z
        geo = f'<box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box>'
        self.models.append(f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <collision name="collision"><geometry>{geo}</geometry></collision>
        <visual name="visual"><geometry>{geo}</geometry>{material(rgb)}</visual>
      </link>
    </model>""")
        self.statics.append({'name': name, 'type': 'box', 'center': [x, y, z], 'yaw': yaw,
                             'size': [sx, sy, sz]})

    def static_cylinder(self, name, x, y, radius, height, rgb):
        geo = f'<cylinder><radius>{radius:.3f}</radius><length>{height:.3f}</length></cylinder>'
        self.models.append(f"""    <model name="{name}">
      <static>true</static>
      <pose>{x:.3f} {y:.3f} {height / 2:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision"><geometry>{geo}</geometry></collision>
        <visual name="visual"><geometry>{geo}</geometry>{material(rgb)}</visual>
      </link>
    </model>""")
        self.statics.append({'name': name, 'type': 'cylinder', 'center': [x, y, height / 2],
                             'radius': radius, 'height': height})

    def line_mover(self, name, cx, cy, yaw_deg, amplitude, w, shape, rgb, z=0.0,
                   keep_free=True):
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
        self.models.append(f"""    <model name="{name}">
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
        self.movers.append({'name': name, 'kind': 'line', 'center': [cx, cy], 'yaw': yaw,
                            'amplitude': amplitude, 'w': w, 'z': z, 'shape': shape})
        if keep_free:
            ux, uy = math.cos(yaw), math.sin(yaw)
            n = int(amplitude * 2 / 1.0) + 1
            for i in range(n + 1):
                s = -amplitude + 2 * amplitude * i / n
                self.keepout.append((cx + s * ux, cy + s * uy, footprint(shape) + 1.5))

    def circle_mover(self, name, cx, cy, radius, w, shape, rgb, start_deg=0.0, z=0.0):
        """Walks the circle of radius around (cx, cy): angle start + w t."""
        start = math.radians(start_deg)
        z_off = shape_center_z(shape)
        links = [link('base', '0 0 0 0 0 0'),
                 link('body', '0 0 0 0 0 0', shape_visual(shape, rgb, z_off).replace(
                     '<pose>0 0', f'<pose>{radius:.3f} 0'))]
        j1, p1 = joint('spin', 'base', 'body', w)
        self.models.append(f"""    <model name="{name}">
      <pose>{cx:.3f} {cy:.3f} {z:.3f} 0 0 {start:.4f}</pose>
{chr(10).join(links)}
      <joint name="anchor" type="fixed"><parent>world</parent><child>base</child></joint>
{j1}
{p1}
    </model>""")
        self.movers.append({'name': name, 'kind': 'circle', 'center': [cx, cy], 'radius': radius,
                            'start': start, 'w': w, 'z': z, 'shape': shape})
        self.keepout.append((cx, cy, radius + footprint(shape) + 1.5))

    def turnstile(self, name, cx, cy, length, height, w, z_bottom=0.3):
        """A bar of length x 0.3 x height turning about its middle at w."""
        shape = {'type': 'box', 'size': [length, 0.3, height]}
        links = [link('base', '0 0 0 0 0 0'),
                 link('bar', '0 0 0 0 0 0', shape_visual(shape, BRICK, z_bottom + height / 2))]
        j1, p1 = joint('spin', 'base', 'bar', w)
        self.models.append(f"""    <model name="{name}">
      <pose>{cx:.3f} {cy:.3f} 0 0 0 0</pose>
{chr(10).join(links)}
      <joint name="anchor" type="fixed"><parent>world</parent><child>base</child></joint>
{j1}
{p1}
    </model>""")
        self.static_cylinder(f'{name}_post', cx, cy, 0.2, z_bottom + height + 0.3, GREY)
        self.movers.append({'name': name, 'kind': 'turnstile', 'center': [cx, cy],
                            'length': length, 'w': w, 'z': z_bottom, 'shape': shape})
        self.keepout.append((cx, cy, length / 2 + 1.5))

    def free(self, x, y, radius, gap):
        for kx, ky, kr in self.keepout:
            if math.hypot(x - kx, y - ky) < kr + radius:
                return False
        for px, py, pr in self.placed:
            if math.hypot(x - px, y - py) < pr + radius + gap:
                return False
        return True

    def scatter(self, region, n_tries, gap, make):
        """Try n_tries random spots in region (x0, x1, y0, y1); make(i, x, y, gap) -> placed?"""
        x0, x1, y0, y1 = region
        count = 0
        for _ in range(n_tries):
            x, y = random.uniform(x0, x1), random.uniform(y0, y1)
            if make(count, x, y, gap):
                count += 1
        return count

    def tree_or_crate(self, prefix, crate_share):
        """make() for scatter: a crate (share crate_share) or a tree, if there is room."""
        def make(i, x, y, gap):
            if random.random() < crate_share:
                sx, sy = random.uniform(1.0, 2.5), random.uniform(1.0, 2.5)
                rad = math.hypot(sx, sy) / 2
                if not self.free(x, y, rad, gap):
                    return False
                h = random.choice([random.uniform(1.0, 2.0), random.uniform(3.0, 8.0)])
                self.static_box(f'{prefix}crate_{i}', x, y, sx, sy, h, CRATE,
                                yaw=random.uniform(0, math.pi))
            else:
                rad = random.uniform(0.15, 0.35)
                if not self.free(x, y, rad, gap):
                    return False
                self.static_cylinder(f'{prefix}tree_{i}', x, y, rad, random.uniform(5, 9), TREE)
            self.placed.append((x, y, rad))
            return True
        return make

    def building(self, name, x, y, gap):
        """A building 5-10 x 5-9 m, 6-10 m tall, if there is room."""
        sx, sy = random.uniform(5, 10), random.uniform(5, 9)
        rad = math.hypot(sx, sy) / 2
        if not self.free(x, y, rad, gap):
            return False
        self.static_box(name, x, y, sx, sy, random.uniform(6, 10), BUILDING)
        self.placed.append((x, y, rad))
        return True

    def sdf(self, world_name, comment, ground_size=120):
        """The whole SDF file: header (physics, light, ground) of recovery_course.sdf."""
        from pathlib import Path
        header = (Path(__file__).resolve().parent / 'worlds' / 'recovery_course.sdf').read_text()
        light_end = header.index('</spherical_coordinates>') + len('</spherical_coordinates>')
        head = header[:light_end].replace('<world name="recovery_course">',
                                          f'<world name="{world_name}">')
        head = head.replace('<size>100 100</size>', f'<size>{ground_size} {ground_size}</size>')
        return head + comment + '\n'.join(self.models) + '\n  </world>\n</sdf>\n'
