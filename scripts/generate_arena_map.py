#!/usr/bin/env python3
"""Generate exact ground-truth occupancy map (PGM + YAML) for worlds/arena_3x3.world."""

from pathlib import Path

RESOLUTION = 0.05  # meters per pixel
# Map spans x in [-2.0, 2.0], y in [-2.0, 2.0] => 80 x 80 pixels
ORIGIN_X = -2.0
ORIGIN_Y = -2.0
WIDTH = 80
HEIGHT = 80

# Occupied rectangles: (cx, cy, sx, sy) matching arena_3x3.world
OBSTACLES = [
    # Walls
    (0.0, 1.55, 3.20, 0.10),
    (0.0, -1.55, 3.20, 0.10),
    (1.55, 0.0, 0.10, 3.00),
    (-1.55, 0.0, 0.10, 3.00),
    # Fixed boxes
    (-0.45, 0.55, 0.32, 0.32),
    (0.55, -0.45, 0.32, 0.32),
    (0.55, 0.65, 0.28, 0.28),
    (-0.55, -0.50, 0.28, 0.28),
]


def is_occupied(x: float, y: float) -> bool:
    for cx, cy, sx, sy in OBSTACLES:
        if abs(x - cx) <= sx / 2.0 and abs(y - cy) <= sy / 2.0:
            return True
    return False


def is_inside_arena(x: float, y: float) -> bool:
    return abs(x) <= 1.55 and abs(y) <= 1.55


def main() -> None:
    out_dir = Path(__file__).resolve().parent.parent / 'maps'
    out_dir.mkdir(parents=True, exist_ok=True)

    # PGM binary (P5): row 0 is TOP (max y), row HEIGHT-1 is BOTTOM (min y)
    pixels = bytearray(WIDTH * HEIGHT)
    for row in range(HEIGHT):
        y = ORIGIN_Y + (HEIGHT - 1 - row + 0.5) * RESOLUTION
        for col in range(WIDTH):
            x = ORIGIN_X + (col + 0.5) * RESOLUTION
            idx = row * WIDTH + col
            if is_occupied(x, y):
                pixels[idx] = 0      # occupied (black)
            elif is_inside_arena(x, y):
                pixels[idx] = 254    # free (white)
            else:
                pixels[idx] = 205    # unknown outside walls (gray)

    pgm_path = out_dir / 'arena_3x3.pgm'
    with pgm_path.open('wb') as f:
        f.write(f'P5\n{WIDTH} {HEIGHT}\n255\n'.encode('ascii'))
        f.write(pixels)

    yaml_path = out_dir / 'arena_3x3.yaml'
    yaml_path.write_text(
        'image: arena_3x3.pgm\n'
        'mode: trinary\n'
        f'resolution: {RESOLUTION}\n'
        f'origin: [{ORIGIN_X}, {ORIGIN_Y}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.25\n',
        encoding='utf-8',
    )
    print(f'Wrote {pgm_path} and {yaml_path}')


if __name__ == '__main__':
    main()
