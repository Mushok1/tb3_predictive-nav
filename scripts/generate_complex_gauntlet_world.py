#!/usr/bin/env python3
"""Generate worlds/complex_gauntlet.world and maps/complex_gauntlet{,_walls_only}.{pgm,yaml}.

6.0 x 6.0 m interior multi-zone arena combining:
  - Tight 35-45 cm doorways with 90-deg turns (SW->SE 36 cm, SW->Hub 40 cm,
    SE->Hub 35 cm, Hub->NW 38 cm, Hub->NE 45 cm, plus 68 cm East express lane)
  - Cluttered static box/pillar/baffle fields (SW slalom, SE crate room, NW/NE pockets)
  - Central crossroads island (0.47 m passages north & south of hub_pillar)
  - 8 collision-free patrolling moving-cylinder lanes (incl. crossing hub & doorways)

Outputs:
  - worlds/complex_gauntlet.world
  - maps/complex_gauntlet.{pgm,yaml}             (full static map: walls + dividers + boxes)
  - maps/complex_gauntlet_walls_only.{pgm,yaml}  (outer walls only: boxes/dividers via LiDAR)
"""

import math
from pathlib import Path
from typing import List, Tuple

RESOLUTION = 0.05
HALF_X = 3.00
HALF_Y = 3.00
PAD = 0.50

Box = Tuple[str, float, float, float, float, float]  # (name, cx, cy, sx, sy, sz)

OUTER_WALLS: List[Box] = [
    ('wall_north',  0.00,  3.05, 6.20, 0.10, 0.50),
    ('wall_south',  0.00, -3.05, 6.20, 0.10, 0.50),
    ('wall_east',   3.05,  0.00, 0.10, 6.00, 0.50),
    ('wall_west',  -3.05,  0.00, 0.10, 6.00, 0.50),
]

# Structural dividers forming chambers and 35-45 cm tight doorways
DIVIDERS: List[Box] = [
    # Vertical SW <-> SE wall (x in [-0.30, +0.30]); 36 cm doorway at y in [-2.38, -2.02]
    ('south_div_bot',  0.000, -2.690, 0.60, 0.62, 0.45),
    ('south_div_top',  0.000, -1.410, 0.60, 1.22, 0.45),

    # Horizontal south <-> hub wall (y in [-0.80, -0.35]):
    #   SW->Hub 40 cm gap at x in [-2.25, -1.85]
    #   SE->Hub 35 cm gap at x in [+1.50, +1.85]
    #   SE->East 62 cm lane at x in [+2.38, +3.00]
    ('mid_s_left',    -2.625, -0.575, 0.75, 0.45, 0.45),
    ('mid_s_bridge',  -0.175, -0.575, 3.35, 0.45, 0.45),
    ('mid_s_far',      2.115, -0.575, 0.53, 0.45, 0.45),

    # Horizontal hub <-> north wall (y in [+0.95, +1.40]):
    #   Hub->NW 38 cm gap at x in [-2.20, -1.82]
    #   Hub->NE 45 cm gap at x in [+0.40, +0.85]
    #   East express 68 cm lane at x in [+2.32, +3.00]
    ('mid_n_west',    -2.600,  1.175, 0.80, 0.45, 0.45),
    ('mid_n_center',  -0.710,  1.175, 2.22, 0.45, 0.45),
    ('mid_n_east',     1.585,  1.175, 1.47, 0.45, 0.45),

    # North partition between NW and NE (x in [-0.15, +0.15], y in [+1.40, +2.30])
    ('north_div',      0.000,  1.850, 0.30, 0.90, 0.45),
]

# Static clutter boxes, pillars, baffles, and central crossroads island
CLUTTER_BOXES: List[Box] = [
    # SW slalom approach to the 36 cm East gate
    ('sw_pillar_1',   -1.350, -2.150, 0.26, 0.26, 0.40),
    ('sw_baffle_1',   -1.550, -1.200, 0.90, 0.24, 0.40),

    # SE cluttered room
    ('se_box_1',       1.250, -1.350, 0.32, 0.32, 0.40),
    ('se_box_2',       2.200, -2.150, 0.34, 0.34, 0.40),
    ('se_box_3',       0.950, -2.650, 0.26, 0.26, 0.40),

    # Central hub crossroads island (0.47 m gaps north & south to dividers)
    ('hub_pillar',     0.000,  0.300, 0.40, 0.36, 0.42),

    # NW clutter & pocket
    ('nw_pillar',     -1.150,  2.180, 0.28, 0.28, 0.40),
    ('nw_box_2',      -2.350,  2.200, 0.28, 0.28, 0.40),

    # NE tight 37 cm northern bypass baffle (y in [2.13, 2.63] -> 0.37 m to north wall)
    ('ne_baffle',      1.950,  2.380, 0.24, 0.50, 0.40),
]

INTERIOR_OBSTACLES: List[Box] = DIVIDERS + CLUTTER_BOXES
ALL_OBSTACLES: List[Box] = OUTER_WALLS + INTERIOR_OBSTACLES

# Moving cylinder patrol lanes (r=0.08 m): match PATROL_LANES_COMPLEX_GAUNTLET in moving_obstacles.py
PATROL_LANES = [
    ('hub_ew_upper',  (-2.55,  0.72), ( 2.55,  0.72)),
    ('hub_ew_lower',  ( 2.55, -0.10), (-2.55, -0.10)),
    ('east_express',  ( 2.66, -2.55), ( 2.66,  2.55)),
    ('se_cross',      ( 0.62, -1.74), ( 2.50, -1.74)),
    ('north_ew',      (-2.55,  2.68), ( 1.55,  2.68)),
    ('sw_ew',         (-2.55, -1.67), (-0.62, -1.67)),
    ('door_45_cross', ( 0.625, 0.05), ( 0.625, 2.00)),
    ('door_38_cross', (-2.01,  1.78), (-2.01,  0.58)),
]

# Nav2 test waypoints spanning every zone & doorway
WAYPOINTS = [
    ('spawn_sw',   -2.25, -2.25),
    ('se_entry',    0.72, -2.20),
    ('se_east',     2.66, -1.25),
    ('hub_west',   -1.35,  0.30),
    ('hub_east',    1.35,  0.30),
    ('ne_pocket',   1.30,  2.15),
    ('nw_pocket',  -1.75,  2.55),
    ('nw_corner',  -2.60,  1.75),
]


def box_xml(name: str, cx: float, cy: float, sx: float, sy: float, sz: float, mat_rgb: str) -> str:
    cz = sz / 2.0
    return (
        f'        <collision name="{name}_col">\n'
        f'          <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>\n'
        f'          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>\n'
        f'        </collision>\n'
        f'        <visual name="{name}_vis">\n'
        f'          <pose>{cx:.4f} {cy:.4f} {cz:.4f} 0 0 0</pose>\n'
        f'          <geometry><box><size>{sx:.4f} {sy:.4f} {sz:.4f}</size></box></geometry>\n'
        f'          <material>{mat_rgb}</material>\n'
        f'        </visual>\n'
    )


def write_world(out_path: Path) -> None:
    outer_mat = '<ambient>0.65 0.65 0.65 1</ambient><diffuse>0.75 0.75 0.75 1</diffuse>'
    div_mat = '<ambient>0.35 0.45 0.55 1</ambient><diffuse>0.45 0.58 0.70 1</diffuse>'
    box_mat = '<ambient>0.82 0.62 0.30 1</ambient><diffuse>0.88 0.68 0.34 1</diffuse>'

    outer_str = ''.join(box_xml(*w, outer_mat) for w in OUTER_WALLS)
    div_str = ''.join(box_xml(*w, div_mat) for w in DIVIDERS)
    box_str = ''.join(box_xml(*w, box_mat) for w in CLUTTER_BOXES)

    sdf = f'''<?xml version="1.0"?>
<sdf version="1.6">
  <world name="complex_gauntlet">

    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>
    <scene><shadows>false</shadows></scene>

    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/gazebo</namespace></ros>
      <update_rate>20.0</update_rate>
    </plugin>

    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>0.0 -6.4 7.8 0 0.88 1.57</pose>
        <view_controller>orbit</view_controller>
        <projection_type>perspective</projection_type>
      </camera>
    </gui>

    <physics type="ode">
      <real_time_update_rate>1000.0</real_time_update_rate>
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <ode>
        <solver>
          <type>quick</type>
          <iters>150</iters>
          <precon_iters>0</precon_iters>
          <sor>1.400000</sor>
          <use_dynamic_moi_rescaling>1</use_dynamic_moi_rescaling>
        </solver>
        <constraints>
          <cfm>0.00001</cfm>
          <erp>0.2</erp>
          <contact_max_correcting_vel>2000.000000</contact_max_correcting_vel>
          <contact_surface_layer>0.01000</contact_surface_layer>
        </constraints>
      </ode>
    </physics>

    <model name="arena_walls">
      <static>true</static>
      <link name="outer_walls">
{outer_str}      </link>
    </model>

    <!-- Chamber dividers with 35 / 36 / 38 / 40 / 45 cm tight doorways & 62-68 cm east bypass -->
    <model name="gauntlet_dividers">
      <static>true</static>
      <link name="divider_walls">
{div_str}      </link>
    </model>

    <!-- Static clutter pillars, crates, baffles, and central crossroads island -->
    <model name="gauntlet_clutter">
      <static>true</static>
      <link name="clutter_boxes">
{box_str}      </link>
    </model>

  </world>
</sdf>
'''
    out_path.write_text(sdf, encoding='utf-8')
    print(f'Wrote {out_path}')


def write_map(out_dir: Path, stem: str, boxes: List[Box]) -> None:
    origin_x = -(HALF_X + PAD)
    origin_y = -(HALF_Y + PAD)
    width = int(round((2.0 * (HALF_X + PAD)) / RESOLUTION))
    height = int(round((2.0 * (HALF_Y + PAD)) / RESOLUTION))

    def is_occ(x: float, y: float) -> bool:
        for _, cx, cy, sx, sy, _ in boxes:
            if abs(x - cx) <= sx / 2.0 and abs(y - cy) <= sy / 2.0:
                return True
        return False

    pixels = bytearray(width * height)
    for row in range(height):
        y = origin_y + (height - 1 - row + 0.5) * RESOLUTION
        for col in range(width):
            x = origin_x + (col + 0.5) * RESOLUTION
            idx = row * width + col
            if is_occ(x, y):
                pixels[idx] = 0
            elif abs(x) <= (HALF_X + 0.05) and abs(y) <= (HALF_Y + 0.05):
                pixels[idx] = 254
            else:
                pixels[idx] = 205

    pgm = out_dir / f'{stem}.pgm'
    with pgm.open('wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
        f.write(pixels)

    yml = out_dir / f'{stem}.yaml'
    yml.write_text(
        f'image: {stem}.pgm\n'
        'mode: trinary\n'
        f'resolution: {RESOLUTION}\n'
        f'origin: [{origin_x:.2f}, {origin_y:.2f}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.25\n',
        encoding='utf-8',
    )
    print(f'Wrote {pgm} and {yml} ({width}x{height})')


def min_dist_to_boxes(x: float, y: float, boxes: List[Box]) -> Tuple[float, str]:
    best = float('inf')
    best_name = ''
    for name, cx, cy, sx, sy, _ in boxes:
        dx = max(abs(x - cx) - sx / 2.0, 0.0)
        dy = max(abs(y - cy) - sy / 2.0, 0.0)
        d = math.hypot(dx, dy)
        if d < best:
            best = d
            best_name = name
    return best, best_name


def verify_geometry() -> None:
    print('=== Doorway / gap center clearances (half-width) ===')
    gaps = [
        ('SW->SE doorway (36 cm)',        0.000, -2.200),
        ('SW->Hub doorway (40 cm)',      -2.050, -0.575),
        ('SE->Hub doorway (35 cm)',       1.675, -0.575),
        ('SE->East lane (62 cm)',         2.690, -0.575),
        ('Hub->NW doorway (38 cm)',      -2.010,  1.175),
        ('Hub->NE doorway (45 cm)',       0.625,  1.175),
        ('Hub->East lane (68 cm)',        2.660,  1.175),
        ('NE baffle N bypass (37 cm)',    1.950,  2.815),
        ('Hub pillar N gap (47 cm)',      0.000,  0.715),
        ('Hub pillar S gap (47 cm)',      0.000, -0.115),
    ]
    for label, x, y in gaps:
        d, name = min_dist_to_boxes(x, y, ALL_OBSTACLES)
        print(f'  {label:30s}: width={2*d:.3f} m (nearest: {name})')

    print('=== Patrol lane min clearances (cylinder r=0.08 m) ===')
    bad = False
    for lane_name, p0, p1 in PATROL_LANES:
        best = float('inf')
        best_name = ''
        steps = 80
        for i in range(steps + 1):
            t = i / steps
            x = p0[0] + t * (p1[0] - p0[0])
            y = p0[1] + t * (p1[1] - p0[1])
            d, name = min_dist_to_boxes(x, y, ALL_OBSTACLES)
            if d < best:
                best = d
                best_name = name
        status = 'OK' if best >= 0.16 else 'TOO_CLOSE'
        if status != 'OK':
            bad = True
        print(f'  {lane_name:16s}: min_center_dist={best:.3f} m (surface={best-0.08:.3f} m, {best_name}) [{status}]')

    print('=== Waypoint clearances (Burger r=0.105 m) ===')
    for wp_name, x, y in WAYPOINTS:
        d, name = min_dist_to_boxes(x, y, ALL_OBSTACLES)
        status = 'OK' if d >= 0.22 else 'TIGHT'
        if d < 0.15:
            bad = True
        print(f'  {wp_name:12s} ({x:+.2f}, {y:+.2f}): dist={d:.3f} m ({name}) [{status}]')

    if bad:
        raise SystemExit('Geometry verification FAILED!')


if __name__ == '__main__':
    pkg_dir = Path(__file__).resolve().parent.parent
    verify_geometry()
    write_world(pkg_dir / 'worlds' / 'complex_gauntlet.world')
    write_map(pkg_dir / 'maps', 'complex_gauntlet', ALL_OBSTACLES)
    write_map(pkg_dir / 'maps', 'complex_gauntlet_walls_only', OUTER_WALLS)
