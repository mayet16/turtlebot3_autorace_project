"""AutoRace missions in the simulated world (T08.0): which objects belong to which mission.

Each mission can be switched off, because the real arena does not have all of them. A switched
off mission has no objects in the world: no sign, no traffic light, no bar, no barriers, no
tunnel. The robot side uses the same mission names (autorace_missions, T08.1).

  missions:=all | none | traffic_light,parking,...   (true/false are kept as all/none)

Lap order from the start line: traffic_light, intersection, construction, parking,
level_crossing, tunnel.

Gazebo Harmonic has no ROBOTIS Classic plugins, so the world text is adapted here and the
moving parts are driven by the mission_world node:
  traffic light   3 models at the same place, one per lamp texture; only the lit one is shown
  level crossing  the bar is static and moved by set_pose (down / up), like the ROBOTIS plugin
  intersection    the arrow sign at the fork is a left or a right arrow (chosen at launch)
  parking         a parked TurtleBot3 in the left or the right slot (chosen at launch)

All coordinates are world metres. The track texture maps u = (2 - x) / 4 * 520 px,
v = (y + 2) / 4 * 496 px; the parking slots and gates below were measured on it.
"""
import math
import os
import random
import re
import xml.etree.ElementTree as ET

import numpy as np

MISSIONS = ('traffic_light', 'intersection', 'construction', 'parking', 'level_crossing',
            'tunnel')

# world objects of each mission: included models (uri name) and inline models
OBJECTS = {
    'traffic_light': ('traffic_light',),
    'intersection': ('traffic_intersection', 'traffic_right', 'traffic_noentry'),
    'construction': ('traffic_construction', 'barrier_1', 'barrier_2', 'barrier_3'),
    'parking': ('traffic_parking', 'traffic_pl_left'),
    'level_crossing': ('traffic_stop', 'traffic_bar'),
    'tunnel': ('traffic_tunnel', 'tunnel_wall', 'tunnel_obstacle'),
}

LIGHT_PHASES = (('red', 5.0), ('yellow', 1.0), ('green', 5.0))   # ROBOTIS traffic_light_plugin
LIGHT_HIDDEN_Z = -2.0
BAR_PERIOD = 10.0                                                  # ROBOTIS traffic_bar_plugin
# (x, y, z, roll, pitch, yaw). Down: the world pose; up: the ROBOTIS up pose, same offset.
BAR_DOWN = (-0.80, 1.26, 0.125, 0.0, 0.0, -1.57)
BAR_UP = (-0.70, 1.11, 0.275, 0.0, -1.57, -1.57)

# parking slots: x range, y range (the robot enters the aisle going -y; left slot = +x side)
PARKING_SLOTS = {'left': ((0.627, 0.865), (0.504, 1.012)),
                 'right': ((0.131, 0.377), (0.504, 1.012))}

# approximate area of each mission, for the time spent in it: (x_min, x_max, y_min, y_max)
ZONES = {
    'traffic_light': (0.70, 1.62, -1.95, -1.55),
    'intersection': (0.85, 2.00, -1.60, 0.10),
    'construction': (1.30, 2.00, 0.30, 1.70),
    'parking': (0.08, 0.92, 0.42, 1.63),
    'level_crossing': (-1.00, -0.55, 1.00, 1.55),
    'tunnel': (-2.00, 0.00, -2.00, 0.02),
}
# the two branches of the intersection (around the island), for the branch taken
BRANCHES = {'left': (0.65, 1.35, -1.44, -1.13), 'right': (0.65, 1.35, -0.35, -0.06)}
# stop line of the traffic light: the robot front must not pass it while the light is red
LIGHT_GATE = ((1.30, -1.88), (1.30, -1.60))

# TurtleBot3 burger footprint in base_footprint (body box 0.14 at x -0.032, wheels at y 0.08)
ROBOT_FOOTPRINT = np.array([[0.045, -0.089], [0.045, 0.089], [-0.102, 0.089], [-0.102, -0.089]])
ROBOT_FRONT = 0.045


def parse_missions(text):
    """'all' / 'true' / 'none' / 'false' / 'a,b' -> tuple of mission names in lap order."""
    text = (text or '').strip().lower()
    if text in ('all', 'true'):
        return MISSIONS
    if text in ('', 'none', 'false'):
        return ()
    names = [n.strip() for n in text.split(',') if n.strip()]
    unknown = sorted(set(names) - set(MISSIONS))
    if unknown:
        raise ValueError(f'unknown mission(s) {unknown}; known: {", ".join(MISSIONS)}')
    return tuple(m for m in MISSIONS if m in names)


def choose(value, options, rng=random):
    """'random' -> one of the options, otherwise the value itself (checked)."""
    if value == 'random':
        return rng.choice(options)
    if value not in options:
        raise ValueError(f'{value!r} is not one of {options}')
    return value


def _remove(world, name):
    """Remove an included model (by uri name) or an inline model (by name)."""
    world = re.sub(r'<include>\s*<uri>model://turtlebot3_autorace_2020/' + name +
                   r'</uri>.*?</include>\s*', '', world, flags=re.S)
    return re.sub(rf"<model name='{name}'>.*?\n    </model>\s*", '', world, flags=re.S)


def _include_pose(world, name):
    m = re.search(r'<uri>model://turtlebot3_autorace_2020/' + name + r'</uri>\s*<pose>([^<]+)',
                  world)
    return m.group(1).split() if m else None


LIGHT_MODEL = """<model name='traffic_light_{colour}'>
      <static>true</static>
      <pose>{x} {y} {z} 0 0 {yaw}</pose>
      <link name='traffic_light'>
        <collision name='collision'>
          <geometry><box><size>0.12 0.025 0.25</size></box></geometry>
        </collision>
        <visual name='visual'>
          <geometry><box><size>0.12 0.025 0.25</size></box></geometry>
          <material>
            <diffuse>1 1 1 1</diffuse><ambient>1 1 1 1</ambient>
            <pbr><metal>
              <albedo_map>model://turtlebot3_autorace_2020/traffic_light/materials/textures/traffic_light_{colour}.png</albedo_map>
              <metalness>0</metalness><roughness>1</roughness>
            </metal></pbr>
          </material>
        </visual>
      </link>
    </model>
    """

PARKED_ROBOT = """<model name='parked_robot'>
      <static>true</static>
      <pose>{x} {y} 0 0 0 {yaw}</pose>
      <link name='base_link'>
        <collision name='base_collision'>
          <pose>-0.032 0 0.070 0 0 0</pose>
          <geometry><box><size>0.14 0.14 0.14</size></box></geometry>
        </collision>
        <collision name='lidar_collision'>
          <pose>-0.020 0 0.161 0 0 0</pose>
          <geometry><cylinder><radius>0.0508</radius><length>0.055</length></cylinder></geometry>
        </collision>
        <visual name='base_visual'>
          <pose>-0.032 0 0 0 0 0</pose>
          <geometry><mesh><uri>model://turtlebot3_common/meshes/bases/burger_base.stl</uri>
            <scale>0.001 0.001 0.001</scale></mesh></geometry>
          <material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material>
        </visual>
        <visual name='lidar_visual'>
          <pose>-0.032 0 0.171 0 0 0</pose>
          <geometry><mesh><uri>model://turtlebot3_common/meshes/sensors/lds.stl</uri>
            <scale>0.001 0.001 0.001</scale></mesh></geometry>
          <material><ambient>0.2 0.2 0.2 1</ambient><diffuse>0.2 0.2 0.2 1</diffuse></material>
        </visual>
        <visual name='left_wheel'>
          <pose>0 0.08 0.023 -1.57 0 0</pose>
          <geometry><cylinder><radius>0.033</radius><length>0.018</length></cylinder></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
        </visual>
        <visual name='right_wheel'>
          <pose>0 -0.08 0.023 -1.57 0 0</pose>
          <geometry><cylinder><radius>0.033</radius><length>0.018</length></cylinder></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
        </visual>
      </link>
    </model>
    """


def parked_robot_pose(slot):
    (x0, x1), (y0, y1) = PARKING_SLOTS[slot]
    return (x0 + x1) / 2, (y0 + y1) / 2, -math.pi / 2     # parked facing -y, like the robot


def mission_world(world, missions, arrow='right', parked_slot='left'):
    """World SDF text -> world with only the objects of `missions`, adapted for Harmonic.

    arrow: the arrow sign at the intersection fork ('left' or 'right').
    parked_slot: the occupied parking slot ('left' or 'right').
    """
    for mission in MISSIONS:
        if mission not in missions:
            for name in OBJECTS[mission]:
                world = _remove(world, name)
    extra = ''
    if 'traffic_light' in missions:
        x, y, z, _, _, yaw = _include_pose(world, 'traffic_light')
        world = _remove(world, 'traffic_light')
        for colour, _ in LIGHT_PHASES:
            shown = colour == LIGHT_PHASES[0][0]
            extra += LIGHT_MODEL.format(colour=colour, x=x, y=y,
                                        z=z if shown else LIGHT_HIDDEN_Z, yaw=yaw)
    if 'intersection' in missions and arrow == 'left':
        world = world.replace('model://turtlebot3_autorace_2020/traffic_right<',
                              'model://turtlebot3_autorace_2020/traffic_left<')
    if 'level_crossing' in missions:
        # static, moved by set_pose (the ROBOTIS plugin also sets the pose directly)
        world = re.sub(r'(<uri>model://turtlebot3_autorace_2020/traffic_bar</uri>\s*)',
                       r'\1<static>true</static>\n      ', world)
    if 'parking' in missions:
        x, y, yaw = parked_robot_pose(parked_slot)
        extra += PARKED_ROBOT.format(x=x, y=y, yaw=yaw)
    if 'tunnel' in missions:
        world = _tall_tunnel_obstacles(world)
    end = world.rindex('</world>')
    return world[:end] + extra + world[end:]


def _tall_tunnel_obstacles(world):
    """Make the visual cylinders of the tunnel obstacles as long as their collisions.

    The ROBOTIS world has visuals of 0.25 m (centred on the floor: 0.125 m high) and collisions
    of 0.464 m. The Gazebo Classic ray sensor of the ROBOTIS simulation hits the collisions,
    but the gpu_lidar of Gazebo Harmonic sees only visuals: its beam (0.172 m) would pass over
    the obstacles.
    """
    a = world.index("<model name='tunnel_obstacle'>")
    b = world.index('</model>', a)
    block = re.sub(r'(<visual name=[^>]*>.*?<length>)0\.25(</length>)', r'\g<1>0.46418\2',
                   world[a:b], flags=re.S)
    return world[:a] + block + world[b:]


# ---------------------------------------------------------------- object footprints (2D)

def _pose(text):
    v = [float(a) for a in (text or '0 0 0 0 0 0').split()]
    return v + [0.0] * (6 - len(v))


def _matrix(p):
    """4x4 transform of an SDF pose x y z roll pitch yaw."""
    x, y, z, r, pi, ya = p
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(pi), math.sin(pi),
                              math.cos(ya), math.sin(ya))
    m = np.eye(4)
    m[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                 [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                 [-sp, cp * sr, cp * cr]]
    m[:3, 3] = [x, y, z]
    return m


def _boxes(model, model_matrix):
    """Collision shapes of a <model> element: list of (N x 3 corners in the world).

    Boxes: their 8 corners. Cylinders: a 16-sided prism (the tunnel obstacles are cylinders:
    their bounding box sticks out 4 cm beyond them at the corners).
    """
    out = []
    for link in model.iter('link'):
        lm = model_matrix @ _matrix(_pose(link.findtext('pose')))
        for col in link.iter('collision'):
            cm = lm @ _matrix(_pose(col.findtext('pose')))
            geo = col.find('geometry')
            if geo.find('box') is not None:
                sx, sy, sz = map(float, geo.find('box').findtext('size').split())
                corners = np.array([[a, b, c, 1.0] for a in (-sx / 2, sx / 2)
                                    for b in (-sy / 2, sy / 2) for c in (-sz / 2, sz / 2)])
            elif geo.find('cylinder') is not None:
                r = float(geo.find('cylinder').findtext('radius'))
                sz = float(geo.find('cylinder').findtext('length'))
                angles = np.arange(16) * 2 * math.pi / 16
                corners = np.array([[r * math.cos(a), r * math.sin(a), c, 1.0]
                                    for a in angles for c in (-sz / 2, sz / 2)])
            else:
                continue
            out.append((cm @ corners.T).T[:, :3])
    return out


def object_footprints(world, models_dir, names):
    """{name: [convex polygon (N x 2) per collision]} of the given models, at their world pose.

    Only the parts above the floor (top > 1 cm) count: the course itself is not an obstacle.
    """
    root = ET.fromstring(world)
    w = root.find('world')
    found = {}
    for inc in w.findall('include'):
        name = inc.findtext('uri').rsplit('/', 1)[-1]
        if name in names:
            m = ET.parse(os.path.join(models_dir, name, 'model.sdf')).getroot().find('model')
            found[name] = _boxes(m, _matrix(_pose(inc.findtext('pose'))))
    for m in w.findall('model'):
        if m.get('name') in names:
            found[m.get('name')] = _boxes(m, _matrix(_pose(m.findtext('pose'))))
    return {name: [convex_hull(c[:, :2]) for c in boxes if c[:, 2].max() > 0.01]
            for name, boxes in found.items()}


def model_footprint(models_dir, name, pose):
    """Footprint polygons of a model of models_dir at pose (x, y, z, roll, pitch, yaw)."""
    m = ET.parse(os.path.join(models_dir, name, 'model.sdf')).getroot().find('model')
    return [convex_hull(c[:, :2]) for c in _boxes(m, _matrix(pose)) if c[:, 2].max() > 0.01]


def convex_hull(points):
    """Convex hull of 2D points, counter-clockwise (monotone chain)."""
    pts = sorted(set(map(tuple, np.round(points, 6))))
    if len(pts) < 3:
        return np.array(pts)

    def half(seq):
        h = []
        for p in seq:
            while len(h) >= 2 and ((h[-1][0] - h[-2][0]) * (p[1] - h[-2][1]) -
                                   (h[-1][1] - h[-2][1]) * (p[0] - h[-2][0])) <= 0:
                h.pop()
            h.append(p)
        return h
    lower, upper = half(pts), half(reversed(pts))
    return np.array(lower[:-1] + upper[:-1])


def robot_polygon(x, y, yaw, footprint=ROBOT_FOOTPRINT):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.stack([x + c * footprint[:, 0] - s * footprint[:, 1],
                     y + s * footprint[:, 0] + c * footprint[:, 1]], axis=1)


def _inside(points, poly):
    """Which points are inside the convex counter-clockwise polygon poly."""
    a = poly
    b = np.roll(poly, -1, axis=0)
    cross = ((b[:, 0] - a[:, 0])[None] * (points[:, 1:2] - a[:, 1][None]) -
             (b[:, 1] - a[:, 1])[None] * (points[:, 0:1] - a[:, 0][None]))
    return np.all(cross >= 0, axis=1)


def _point_segment_distance(points, a, b):
    ab = b - a
    t = np.clip(((points - a) @ ab) / max(ab @ ab, 1e-12), 0.0, 1.0)
    return np.linalg.norm(points - (a + t[:, None] * ab), axis=1)


def polygon_distance(p, q):
    """Distance between two convex polygons (0 if they touch or overlap)."""
    p, q = convex_hull(p), convex_hull(q)
    if _inside(p, q).any() or _inside(q, p).any():
        return 0.0
    best = math.inf
    for poly, other in ((p, q), (q, p)):
        for a, b in zip(poly, np.roll(poly, -1, axis=0)):
            best = min(best, float(_point_segment_distance(other, a, b).min()))
    # crossing edges without a vertex inside (e.g. a cross shape)
    for a, b in zip(p, np.roll(p, -1, axis=0)):
        for c, d in zip(q, np.roll(q, -1, axis=0)):
            if _segments_cross(a, b, c, d):
                return 0.0
    return best


def _segments_cross(a, b, c, d):
    def orient(p, q, r):
        return np.sign((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]))
    return (orient(a, b, c) * orient(a, b, d) < 0) and (orient(c, d, a) * orient(c, d, b) < 0)


def in_rect(x, y, rect):
    x0, x1, y0, y1 = rect
    return x0 <= x <= x1 and y0 <= y <= y1


def crossed_gate(p0, p1, gate):
    """Return True if the move p0 -> p1 crosses the gate segment."""
    return _segments_cross(np.asarray(p0), np.asarray(p1), np.asarray(gate[0]),
                           np.asarray(gate[1]))


def parked_in(polygon, slot):
    """Return True if the whole robot polygon is inside the parking slot."""
    (x0, x1), (y0, y1) = PARKING_SLOTS[slot]
    return bool(np.all((polygon[:, 0] >= x0) & (polygon[:, 0] <= x1) &
                       (polygon[:, 1] >= y0) & (polygon[:, 1] <= y1)))
