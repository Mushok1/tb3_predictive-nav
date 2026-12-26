#!/usr/bin/env python3
"""Generate worlds/tight_corridor_35cm.world and maps/tight_corridor_35cm.{pgm,yaml} from a single wall spec.

4.0 x 4.0 m interior arena partitioned into 4 chambers connected ONLY by 4 narrow corridors
(zero wider bypasses), matching real-world 35-40 cm tight wall passages + 90-deg turns into them:
  - SW <-> SE: 35.0 cm x 0.80 m horizontal corridor (y in [-1.35, -1.00], center y = -1.175)
  - SE <-> NE: 36.0 cm x 0.80 m vertical   corridor (x in [+1.07, +1.43], center x = +1.250)
  - NE <-> NW: 38.0 cm x 0.80 m horizontal corridor (y in [+1.06, +1.44], center y = +1.250)
  - NW <-> SW: 40.0 cm x 0.80 m vertical   corridor (x in [-1.40, -1.00], center x = -1.200)
"""

from pathlib import Path
from typing import List, Tuple

RESOLUTION = 0.05  # Match real Cartographer SLAM 0.05 m global map resolution
HALF_X = 2.00
HALF_Y = 2.00
PAD = 0.50

# Exact axis-aligned boxes: (name, cx, cy, sx, sy, height)
OUTER_WALLS: List[Tuple[str, float, float, float, float, float]] = [
    ('wall_north',  0.00,  2.05, 4.20, 0.10, 0.50),
    ('wall_south',  0.00, -2.05, 4.20, 0.10, 0.50),
    ('wall_east',   2.05,  0.00, 0.10, 4.00, 0.50),
    ('wall_west',  -2.05,  0.00, 0.10, 4.00, 0.50),
]

INTERIOR_WALLS: List[Tuple[str, float, float, float, float, float]] = [
    # Solid central core sealing all 4 chambers apart (x in [-0.30, +0.50], y in [-1.00, +1.06])
    ('core_center',  0.10,   0.03,   0.80,  2.06,  0.45),

    # Divider 1 (SW <-> SE, 35.0 cm corridor at y in [-1.35, -1.00]): South block y in [-2.00, -1.35]
    ('div1_south',   0.10,  -1.675,  0.80,  0.65,  0.45),

    # Divider 2 (SE <-> NE, 36.0 cm corridor at x in [+1.07, +1.43]): West & East blocks (y in [-0.30, +0.50])
    ('div2_west',    0.785,  0.10,   0.57,  0.80,  0.45),
    ('div2_east',    1.715,  0.10,   0.57,  0.80,  0.45),

    # Divider 3 (NE <-> NW, 38.0 cm corridor at y in [+1.06, +1.44]): North block y in [+1.44, +2.00]
    ('div3_north',   0.10,   1.72,   0.80,  0.56,  0.45),

    # Divider 4 (NW <-> SW, 40.0 cm corridor at x in [-1.40, -1.00]): West & East blocks (y in [-0.30, +0.50])
    ('div4_west',   -1.70,   0.10,   0.60,  0.80,  0.45),
    ('div4_east',   -0.65,   0.10,   0.70,  0.80,  0.45),
]

ALL_WALLS = OUTER_WALLS + INTERIOR_WALLS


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
    inner_mat = '<ambient>0.35 0.45 0.55 1</ambient><diffuse>0.45 0.58 0.70 1</diffuse>'
    outer_str = ''.join(box_xml(*w, outer_mat) for w in OUTER_WALLS)
    inner_str = ''.join(box_xml(*w, inner_mat) for w in INTERIOR_WALLS)

    sdf = f'''<?xml version="1.0"?>
<sdf version="1.6">
  <world name="tight_corridor_35cm">

    <include><uri>model://ground_plane</uri></include>
    <include><uri>model://sun</uri></include>
    <scene><shadows>false</shadows></scene>

    <plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">
      <ros><namespace>/gazebo</namespace></ros>
      <update_rate>20.0</update_rate>
    </plugin>

    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>0.0 -4.8 5.6 0 0.85 1.57</pose>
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

    <!-- 35 / 36 / 38 / 40 cm tight corridor dividers (single static link for fast VM physics) -->
    <model name="corridor_walls">
      <static>true</static>
      <link name="inner_walls">
{inner_str}      </link>
    </model>

  </world>
</sdf>
'''
    out_path.write_text(sdf, encoding='utf-8')
    print(f'Wrote {out_path}')


def write_map(out_dir: Path) -> None:
    origin_x = -(HALF_X + PAD)
    origin_y = -(HALF_Y + PAD)
    width = int(round((2.0 * (HALF_X + PAD)) / RESOLUTION))
    height = int(round((2.0 * (HALF_Y + PAD)) / RESOLUTION))

    def is_occ(x: float, y: float) -> bool:
        for _, cx, cy, sx, sy, _ in ALL_WALLS:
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

    pgm = out_dir / 'tight_corridor_35cm.pgm'
    with pgm.open('wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
        f.write(pixels)

    yml = out_dir / 'tight_corridor_35cm.yaml'
    yml.write_text(
        'image: tight_corridor_35cm.pgm\n'
        'mode: trinary\n'
        f'resolution: {RESOLUTION}\n'
        f'origin: [{origin_x:.2f}, {origin_y:.2f}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.25\n',
        encoding='utf-8',
    )
    print(f'Wrote {pgm} and {yml} ({width}x{height})')


def min_wall_dist(x: float, y: float) -> float:
    best = float('inf')
    for _, cx, cy, sx, sy, _ in ALL_WALLS:
        dx = max(abs(x - cx) - sx / 2.0, 0.0)
        dy = max(abs(y - cy) - sy / 2.0, 0.0)
        d = (dx * dx + dy * dy) ** 0.5
        if d < best:
            best = d
    return best


if __name__ == '__main__':
    pkg_dir = Path(__file__).resolve().parent.parent
    write_world(pkg_dir / 'worlds' / 'tight_corridor_35cm.world')
    write_map(pkg_dir / 'maps')

    # Verify exact corridor widths & chamber clearances
    checks = [
        ('Corridor 1 (35 cm) center',  0.10, -1.175),
        ('Corridor 2 (36 cm) center',  1.25,  0.100),
        ('Corridor 3 (38 cm) center',  0.10,  1.250),
        ('Corridor 4 (40 cm) center', -1.20,  0.100),
        ('SW chamber spawn',          -1.15, -1.175),
        ('SE chamber center',          1.25, -1.175),
        ('NE chamber center',          1.25,  1.250),
        ('NW chamber center',         -1.20,  1.250),
    ]
    for label, x, y in checks:
        print(f'  {label:28s}: ({x:+.3f}, {y:+.3f}) -> min_wall_dist = {min_wall_dist(x, y):.3f} m')
