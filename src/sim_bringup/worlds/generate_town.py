#!/usr/bin/env python3
"""Generate town.sdf: a small town for the ArUco follower to search in.

The drone's camera looks straight down, so only things *above* the marker can
hide it. Places the street loop runs under:
  - a viaduct (bridge) crossing the south and north streets,
  - a building with a gate passage over the west street,
  - a gas station canopy on the east street,
  - street trees whose crowns partly cover the east street.

Height rule: everything within ~15 m of the streets stays below 7.5 m, so a
drone flying at ~9 m clears it. Tall towers are kept 20+ m away.

Coordinates are Gazebo ENU: x east, y north, metres. The loop of streets is
the rectangle (-30,-20) -> (30,-20) -> (30,20) -> (-30,20).

`colcon build` runs this (see CMakeLists.txt) and installs the result to
install/sim_bringup/share/sim_bringup/worlds/town.sdf. By hand:
    python3 generate_town.py town.sdf
"""

import math
import random
import sys

ROUTE_X = 30.0      # west/east streets at x = -30 / 30
ROUTE_Y = 20.0      # south/north streets at y = -20 / 20
STREET_HALF = 4.0   # street half-width
WALK = 2.5          # sidewalk width
EXTENT = 70.0       # streets run to +-EXTENT

ASPHALT = (0.22, 0.22, 0.24)
SIDEWALK = (0.62, 0.61, 0.58)
PAVING = (0.72, 0.69, 0.63)
GRASS = (0.33, 0.45, 0.28)
WHITE = (0.95, 0.95, 0.95)
CONCRETE = (0.66, 0.65, 0.62)
GLASS = (0.16, 0.22, 0.30)
ROOF = (0.30, 0.30, 0.32)
FACADES = [
    (0.70, 0.40, 0.32),  # brick
    (0.86, 0.80, 0.66),  # cream
    (0.62, 0.66, 0.70),  # blue grey
    (0.80, 0.62, 0.42),  # ochre
    (0.55, 0.58, 0.52),  # sage
    (0.88, 0.86, 0.82),  # off white
]

rng = random.Random(7)  # fixed seed: same world every run

# Heights of the flat ground layers [m]. Keep them centimetres apart: surfaces
# closer than that flicker (z-fighting) when seen from a distance.
Z_PAVED = 0.04      # park lawn, plaza
Z_ROAD = 0.05       # asphalt
Z_MARKING = 0.08    # lane lines on the asphalt
Z_SIDEWALK = 0.12   # sidewalks: a curb above the road


# Collision mask of everything in the town: all bits but bit 0, which the
# moving target uses (models/moving_target/model.sdf). Two collisions only
# touch if their masks share a bit, so the target passes through the town
# (it follows its route, not physics) while the drone, with the default mask,
# collides with both.
SURFACE = '<surface><contact><collide_bitmask>0xfffe</collide_bitmask></contact></surface>'


def material(color):
    r, g, b = color
    return (f'<material><ambient>{r} {g} {b} 1</ambient>'
            f'<diffuse>{r} {g} {b} 1</diffuse>'
            f'<specular>0.1 0.1 0.1 1</specular></material>')


def geom(shape, dims):
    if shape == 'box':
        return f'<box><size>{dims[0]:g} {dims[1]:g} {dims[2]:g}</size></box>'
    if shape == 'cylinder':
        return f'<cylinder><radius>{dims[0]:g}</radius><length>{dims[1]:g}</length></cylinder>'
    if shape == 'ellipsoid':
        return f'<ellipsoid><radii>{dims[0]:g} {dims[1]:g} {dims[2]:g}</radii></ellipsoid>'
    raise ValueError(shape)


class Model:
    """A static model: one link with any number of visuals/collisions."""

    def __init__(self, name):
        self.name = name
        self.parts = []
        self.count = 0

    def add(self, shape, dims, pos, color, collide=True, yaw=0.0, shadows=True, visible=True):
        self.count += 1
        n = self.count
        pose = f'<pose>{pos[0]:g} {pos[1]:g} {pos[2]:g} 0 0 {yaw:g}</pose>'
        g = geom(shape, dims)
        cast = '' if shadows else '<cast_shadows>false</cast_shadows>'
        if visible:
            self.parts.append(
                f'<visual name="v{n}">{pose}{cast}<geometry>{g}</geometry>{material(color)}</visual>')
        if collide:
            self.parts.append(f'<collision name="c{n}">{pose}<geometry>{g}</geometry>{SURFACE}</collision>')

    def box(self, x0, x1, y0, y1, z0, z1, color, **kw):
        """Axis-aligned box from its extents."""
        self.add('box', (x1 - x0, y1 - y0, z1 - z0),
                 ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), color, **kw)

    def sdf(self):
        body = '\n        '.join(self.parts)
        return (f'    <model name="{self.name}">\n      <static>true</static>\n'
                f'      <link name="link">\n        {body}\n      </link>\n    </model>\n')


def facade_details(m, x0, x1, y0, y1, h, color, roof_units=True, z_min=0.0):
    """Ribbon windows on every floor (from z_min up) and every face, a roof slab, roof units."""
    eps = 0.03
    z = 1.2
    while z + 1.3 < h - 0.4:
        if z < z_min:
            z += 3.0
            continue
        zc0, zc1 = z, z + 1.3
        m.box(x0 + 0.6, x1 - 0.6, y0 - eps, y0, zc0, zc1, GLASS, collide=False)
        m.box(x0 + 0.6, x1 - 0.6, y1, y1 + eps, zc0, zc1, GLASS, collide=False)
        m.box(x0 - eps, x0, y0 + 0.6, y1 - 0.6, zc0, zc1, GLASS, collide=False)
        m.box(x1, x1 + eps, y0 + 0.6, y1 - 0.6, zc0, zc1, GLASS, collide=False)
        z += 3.0
    # Roof slab with a slight overhang, darker than the walls.
    m.box(x0 - 0.15, x1 + 0.15, y0 - 0.15, y1 + 0.15, h - 0.1, h + 0.2, ROOF)
    if roof_units and (x1 - x0) > 5 and (y1 - y0) > 5:
        for _ in range(rng.randint(1, 2)):
            cx = rng.uniform(x0 + 2, x1 - 2)
            cy = rng.uniform(y0 + 2, y1 - 2)
            m.box(cx - 0.8, cx + 0.8, cy - 0.6, cy + 0.6, h + 0.2, h + 1.1, CONCRETE)


def building(name, x0, x1, y0, y1, h, color=None):
    color = color or rng.choice(FACADES)
    m = Model(name)
    m.box(x0, x1, y0, y1, 0, h, color)
    facade_details(m, x0, x1, y0, y1, h, color)
    return m


def streets():
    """Asphalt, sidewalks and lane markings. Visual only: nothing to collide with."""
    m = Model('streets')

    def spans(lo, hi, gaps):
        """[lo, hi] minus the (a, b) gaps, as a list of (a, b)."""
        out, start = [], lo
        for a, b in sorted(gaps):
            if a > start:
                out.append((start, a))
            start = max(start, b)
        if start < hi:
            out.append((start, hi))
        return out

    # Asphalt: the east-west streets run through, the north-south ones stop at
    # them, so no two road surfaces overlap.
    for y in (-ROUTE_Y, ROUTE_Y):
        m.box(-EXTENT, EXTENT, y - STREET_HALF, y + STREET_HALF, 0.0, Z_ROAD, ASPHALT,
              collide=False)
    for x in (-ROUTE_X, ROUTE_X):
        for a, b in spans(-EXTENT, EXTENT, [(y - STREET_HALF, y + STREET_HALF)
                                            for y in (-ROUTE_Y, ROUTE_Y)]):
            m.box(x - STREET_HALF, x + STREET_HALF, a, b, 0.0, Z_ROAD, ASPHALT, collide=False)

    # Sidewalks stop at the crossing roads. The east-west ones cover the
    # corner squares, the north-south ones stop short of them.
    for y in (-ROUTE_Y, ROUTE_Y):
        for s in (-1, 1):
            e = y + s * STREET_HALF
            for a, b in spans(-EXTENT, EXTENT, [(x - STREET_HALF, x + STREET_HALF)
                                                for x in (-ROUTE_X, ROUTE_X)]):
                m.box(a, b, min(e, e + s * WALK), max(e, e + s * WALK), 0.0, Z_SIDEWALK,
                      SIDEWALK, collide=False)
    for x in (-ROUTE_X, ROUTE_X):
        for s in (-1, 1):
            e = x + s * STREET_HALF
            for a, b in spans(-EXTENT, EXTENT, [(y - STREET_HALF - WALK, y + STREET_HALF + WALK)
                                                for y in (-ROUTE_Y, ROUTE_Y)]):
                m.box(min(e, e + s * WALK), max(e, e + s * WALK), a, b, 0.0, Z_SIDEWALK,
                      SIDEWALK, collide=False)

    # Dashed centre lines, skipping intersections.
    def clear_of_crossings(v, crossings):
        return all(abs(v - c) > STREET_HALF + WALK + 1.5 for c in crossings)

    d = -EXTENT + 2
    while d < EXTENT - 2:
        if clear_of_crossings(d + 1.5, (-ROUTE_X, ROUTE_X)):
            for y in (-ROUTE_Y, ROUTE_Y):
                m.box(d, d + 3, y - 0.08, y + 0.08, 0.0, Z_MARKING, WHITE, collide=False)
        if clear_of_crossings(d + 1.5, (-ROUTE_Y, ROUTE_Y)):
            for x in (-ROUTE_X, ROUTE_X):
                m.box(x - 0.08, x + 0.08, d, d + 3, 0.0, Z_MARKING, WHITE, collide=False)
        d += 7
    return m


def plaza_and_helipad():
    """Open paved square south-west of the loop; the drone spawns on the pad."""
    m = Model('plaza')
    m.box(-28, -12, -44, -27, 0.0, Z_PAVED, PAVING, collide=False)
    cx, cy = -20.0, -34.0
    # Pad, yellow ring, pad again, "H": each layer 3 cm above the last.
    for radius, top, c in ((3.0, 0.07, (0.25, 0.25, 0.27)), (2.6, 0.10, (0.85, 0.75, 0.2)),
                           (2.4, 0.13, (0.25, 0.25, 0.27))):
        m.add('cylinder', (radius, top), (cx, cy, top / 2), c, collide=False)
    m.box(cx - 1.0, cx - 0.6, cy - 1.3, cy + 1.3, 0.0, 0.16, WHITE, collide=False)
    m.box(cx + 0.6, cx + 1.0, cy - 1.3, cy + 1.3, 0.0, 0.16, WHITE, collide=False)
    m.box(cx - 0.6, cx + 0.6, cy - 0.2, cy + 0.2, 0.0, 0.16, WHITE, collide=False)
    return m


def viaduct():
    """Elevated road on pillars running north-south at x = 0, over both streets."""
    m = Model('viaduct')
    half_w, z0, z1 = 3.5, 4.8, 5.5
    m.box(-half_w, half_w, -EXTENT, EXTENT, z0, z1, CONCRETE)
    # Railings (parapets).
    for s in (-1, 1):
        m.box(s * half_w - 0.15, s * half_w + 0.15, -EXTENT, EXTENT, z1, z1 + 0.8, CONCRETE)
    # Asphalt and lane markings on top.
    m.box(-half_w + 0.15, half_w - 0.15, -EXTENT, EXTENT, z1, z1 + 0.05, ASPHALT, collide=False)
    d = -EXTENT + 1
    while d < EXTENT - 4:
        m.box(-0.08, 0.08, d, d + 3, z1, z1 + 0.08, WHITE, collide=False)
        d += 7
    # Pillar pairs with a cap beam, kept off the streets and sidewalks.
    for y in (-62, -48, -34, -10, 0, 10, 34, 48, 62):
        for x in (-2.2, 2.2):
            m.add('cylinder', (0.6, z0), (x, y, z0 / 2), CONCRETE)
        m.box(-3.2, 3.2, y - 0.6, y + 0.6, z0 - 0.7, z0, CONCRETE)
    # A couple of parked vans on the deck, for looks.
    for y, color in ((-28, (0.75, 0.15, 0.12)), (22, (0.15, 0.35, 0.7))):
        m.box(-2.6, -0.8, y - 2.4, y + 2.4, z1, z1 + 1.6, color)
        m.box(-2.55, -0.85, y + 1.2, y + 2.3, z1 + 0.6, z1 + 1.4, GLASS, collide=False)
    return m


def gate_building():
    """Building straddling the west street: the road runs through a passage."""
    m = Model('gate_building')
    x = -ROUTE_X
    y0, y1, h = -7.0, 7.0, 6.0
    open_half = STREET_HALF + 0.5   # passage spans the street
    wing = 5.5
    color = FACADES[0]
    gate_z = 3.6
    # Two wings and the block over the passage.
    m.box(x - open_half - wing, x - open_half, y0, y1, 0, h, color)
    m.box(x + open_half, x + open_half + wing, y0, y1, 0, h, color)
    m.box(x - open_half, x + open_half, y0, y1, gate_z, h, color)
    # Darker frame around the passage openings.
    for y in (y0, y1):
        s = -1 if y == y0 else 1
        m.box(x - open_half, x + open_half, y + s * 0.0, y + s * 0.08, gate_z - 0.4, gate_z,
              ROOF, collide=False)
    # Windows on each wing, and only above the opening on the block over it.
    facade_details(m, x - open_half - wing, x - open_half, y0, y1, h, color, roof_units=False)
    facade_details(m, x + open_half, x + open_half + wing, y0, y1, h, color, roof_units=False)
    facade_details(m, x - open_half, x + open_half, y0, y1, h, color, roof_units=False,
                   z_min=gate_z)
    # Passage ceiling lights, just for looks.
    for y in (-4.0, 0.0, 4.0):
        m.box(x - 0.6, x + 0.6, y - 0.2, y + 0.2, gate_z - 0.05, gate_z, WHITE, collide=False,
              shadows=False)
    return m


def gas_station():
    """Canopy over the east street, pumps beside the lane, a kiosk."""
    m = Model('gas_station')
    x = ROUTE_X
    m.box(x - 5, x + 5, -5, 5, 4.4, 4.9, WHITE)                    # canopy
    m.box(x - 5.05, x + 5.05, -5.05, 5.05, 4.37, 4.6, (0.8, 0.12, 0.1))  # red trim
    for px in (x - 4.4, x + 4.4):
        for py in (-4.4, 4.4):
            m.add('cylinder', (0.2, 4.4), (px, py, 2.2), (0.8, 0.8, 0.8))
    for px in (x - 2.6, x + 2.6):
        m.box(px - 0.5, px + 0.5, -2.5, 2.5, 0.0, 0.2, CONCRETE)   # island
        for py in (-1.2, 1.2):
            m.box(px - 0.3, px + 0.3, py - 0.4, py + 0.4, 0.2, 1.7, (0.8, 0.12, 0.1))
    return m


def trees():
    """Street trees on both sides of the east street; crowns reach the lane centre."""
    m = Model('street_trees')
    green = [(0.20, 0.42, 0.18), (0.25, 0.48, 0.20), (0.18, 0.38, 0.16)]
    spots = []
    for y in (-15.5, -11.0, 8.5, 13.0):
        spots += [(ROUTE_X - 3.2, y), (ROUTE_X + 3.2, y)]
    # A few in the central park, away from the route.
    spots += [(-12, 2), (-8, 8), (-13, 10), (10, -2), (8, -9)]
    for x, y in spots:
        r = rng.uniform(2.9, 3.3)
        m.add('cylinder', (0.25, 3.4), (x, y, 1.7), (0.35, 0.25, 0.15))
        m.add('ellipsoid', (r, r, 2.0), (x, y, 4.8), rng.choice(green), collide=False)
        # Crown collision as a plain cylinder inside the ellipsoid.
        m.add('cylinder', (r * 0.8, 3.0), (x, y, 4.8), green[0], visible=False)
    return m


def park():
    m = Model('park')
    m.box(-13.5, -5, -13.5, 13.5, 0.0, Z_PAVED, (0.30, 0.52, 0.27), collide=False)
    m.box(5, 13.5, -13.5, 0, 0.0, Z_PAVED, (0.30, 0.52, 0.27), collide=False)
    return m


def buildings():
    out = []
    near = [
        # Inside the loop (route-adjacent: keep h <= 6).
        ('b_central_w1', -23, -15, -13, -8.5, 5.0),
        ('b_central_w2', -23, -15, 8.5, 13, 4.5),
        ('b_central_e1', 14, 23, -13, -3, 6.0),
        ('b_central_e2', 15, 23, 3, 13, 4.5),
        ('b_central_e3', 6, 12, 5, 13, 5.5),
        # Outside the loop.
        ('b_south_1', 7, 22, -38, -27, 6.0),
        ('b_south_2', -42, -36, -40, -27, 5.0),
        ('b_se', 37, 50, -38, -27, 5.0),
        ('b_east_1', 37, 50, -16, -7, 5.0),
        ('b_east_kiosk', 37.5, 44, -3, 3, 3.5),
        ('b_east_2', 37, 50, 7, 15, 6.0),
        ('b_ne', 37, 50, 27, 40, 6.0),
        ('b_north_1', -22, -8, 27, 38, 5.5),
        ('b_north_2', 8, 22, 27, 36, 5.0),
        ('b_nw', -50, -37, 27, 38, 4.5),
        ('b_west_1', -50, -37, -16, -9, 5.5),
        ('b_west_2', -50, -37, 9, 16, 5.0),
    ]
    for name, x0, x1, y0, y1, h in near:
        out.append(building(name, x0, x1, y0, y1, h))
    # Skyline towers, 20+ m from the route.
    far = [
        ('tower_w', -68, -58, -18, -6, 22.0),
        ('tower_e', 58, 68, 8, 22, 25.0),
        ('tower_n', -18, -8, 52, 62, 18.0),
        ('tower_s', 14, 26, -64, -54, 20.0),
        ('tower_ne', 55, 63, 45, 55, 16.0),
    ]
    for name, x0, x1, y0, y1, h in far:
        out.append(building(name, x0, x1, y0, y1, h, color=rng.choice(FACADES[2:])))
    return out


HEADER = """<?xml version="1.0" encoding="UTF-8"?>
<!-- GENERATED by generate_town.py: edit that and re-run it, not this file. -->
<sdf version="1.9">
  <world name="town">
    <physics type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>
    <atmosphere type="adiabatic"/>
    <scene>
      <grid>false</grid>
      <ambient>0.5 0.5 0.5 1</ambient>
      <background>0.65 0.78 0.92 1</background>
      <shadows>true</shadows>
      <sky/>
    </scene>
    <light name="sun" type="directional">
      <pose>0 0 500 0 0 0</pose>
      <cast_shadows>true</cast_shadows>
      <intensity>1</intensity>
      <direction>0.35 0.45 -0.82</direction>
      <diffuse>0.92 0.90 0.85 1</diffuse>
      <specular>0.25 0.25 0.25 1</specular>
      <attenuation><range>2000</range><constant>1</constant><linear>0</linear><quadratic>0</quadratic></attenuation>
    </light>
    <spherical_coordinates>
      <surface_model>EARTH_WGS84</surface_model>
      <world_frame_orientation>ENU</world_frame_orientation>
      <latitude_deg>47.397971057728974</latitude_deg>
      <longitude_deg>8.546163739800146</longitude_deg>
      <elevation>0</elevation>
    </spherical_coordinates>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
          {surface}
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
          {ground_material}
        </visual>
      </link>
    </model>
"""

FOOTER = """  </world>
</sdf>
"""


def main():
    models = [streets(), plaza_and_helipad(), park(), viaduct(), gate_building(),
              gas_station(), trees()] + buildings()
    text = HEADER.replace('{ground_material}', material(GRASS)).replace('{surface}', SURFACE)
    text += ''.join(m.sdf() for m in models) + FOOTER
    if len(sys.argv) != 2:
        sys.exit(f'usage: {sys.argv[0]} OUTPUT.sdf')
    path = sys.argv[1]
    with open(path, 'w') as f:
        f.write(text)
    print(f'wrote {path} ({len(models)} models)')


if __name__ == '__main__':
    main()
