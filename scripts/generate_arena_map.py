#!/usr/bin/env python3
"""Generate exact ground-truth occupancy maps (PGM + YAML) for all simulation worlds."""

from pathlib import Path
from typing import List, Tuple

RESOLUTION = 0.05  # meters per pixel


def write_map(
    out_dir: Path,
    name: str,
    obstacles: List[Tuple[float, float, float, float]],
    half_x: float,
    half_y: float,
    pad: float = 0.50,
) -> None:
    origin_x = -(half_x + pad)
    origin_y = -(half_y + pad)
    width = int(round((2.0 * (half_x + pad)) / RESOLUTION))
    height = int(round((2.0 * (half_y + pad)) / RESOLUTION))

    def is_occupied(x: float, y: float) -> bool:
        for cx, cy, sx, sy in obstacles:
            if abs(x - cx) <= sx / 2.0 and abs(y - cy) <= sy / 2.0:
                return True
        return False

    pixels = bytearray(width * height)
    for row in range(height):
        y = origin_y + (height - 1 - row + 0.5) * RESOLUTION
        for col in range(width):
            x = origin_x + (col + 0.5) * RESOLUTION
            idx = row * width + col
            if is_occupied(x, y):
                pixels[idx] = 0      # occupied (black)
            elif abs(x) <= (half_x + 0.05) and abs(y) <= (half_y + 0.05):
                pixels[idx] = 254    # free (white)
            else:
                pixels[idx] = 205    # unknown outside walls (gray)

    pgm_path = out_dir / f'{name}.pgm'
    with pgm_path.open('wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode('ascii'))
        f.write(pixels)

    yaml_path = out_dir / f'{name}.yaml'
    yaml_path.write_text(
        f'image: {name}.pgm\n'
        'mode: trinary\n'
        f'resolution: {RESOLUTION}\n'
        f'origin: [{origin_x:.2f}, {origin_y:.2f}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.25\n',
        encoding='utf-8',
    )
    print(f'Wrote {pgm_path} and {yaml_path} ({width}x{height})')


def main() -> None:
    out_dir = Path(__file__).resolve().parent.parent / 'maps'
    out_dir.mkdir(parents=True, exist_ok=True)

    walls_3x3 = [
        (0.0, 1.55, 3.20, 0.10),
        (0.0, -1.55, 3.20, 0.10),
        (1.55, 0.0, 0.10, 3.00),
        (-1.55, 0.0, 0.10, 3.00),
    ]
    boxes_3x3 = [
        (-0.45, 0.55, 0.32, 0.32),
        (0.55, -0.45, 0.32, 0.32),
        (0.55, 0.65, 0.28, 0.28),
        (-0.55, -0.50, 0.28, 0.28),
    ]
    write_map(out_dir, 'arena_3x3', walls_3x3 + boxes_3x3, 1.50, 1.50)
    write_map(out_dir, 'arena_3x3_open', walls_3x3, 1.50, 1.50)

    crossroads_obs = [
        (0.0, 2.25, 4.60, 0.10),
        (0.0, -2.25, 4.60, 0.10),
        (2.25, 0.0, 0.10, 4.40),
        (-2.25, 0.0, 0.10, 4.40),
        (1.50, 1.50, 1.40, 1.40),
        (-1.50, 1.50, 1.40, 1.40),
        (1.50, -1.50, 1.40, 1.40),
        (-1.50, -1.50, 1.40, 1.40),
    ]
    write_map(out_dir, 'crossroads', crossroads_obs, 2.20, 2.20)

    slalom_obs = [
        (0.0, 1.55, 4.80, 0.10),
        (0.0, -1.55, 4.80, 0.10),
        (2.35, 0.0, 0.10, 3.00),
        (-2.35, 0.0, 0.10, 3.00),
        (-0.85, 0.70, 0.18, 1.50),
        (0.00, -0.70, 0.18, 1.50),
        (0.85, 0.70, 0.18, 1.50),
    ]
    write_map(out_dir, 'slalom', slalom_obs, 2.30, 1.50)


if __name__ == '__main__':
    main()
