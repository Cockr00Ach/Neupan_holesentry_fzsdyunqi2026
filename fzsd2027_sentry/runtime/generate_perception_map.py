#!/usr/bin/env python3
"""Rasterize the known Gazebo fixture as a navigation PGM, not a SLAM result."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image
import yaml


ROOT = Path(__file__).resolve().parents[1]


def box_coverage(xx, yy, x, y, sx, sy, resolution):
    """Occupied pixels overlap the physical box with positive area.

    A face exactly on a pixel boundary does not occupy the neighbouring free
    pixel. Counting that zero-area contact closed a real .70m corridor by two
    extra cells. Non-aligned thin objects still occupy every intersected pixel.
    """
    return ((abs(xx-x) < sx/2+resolution/2-1e-12)
            & (abs(yy-y) < sy/2+resolution/2-1e-12))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path,
                        default=ROOT / 'app/map/generated/perception_navigation_fixture')
    parser.add_argument('--objects',type=Path,default=ROOT/'config/perception_test_objects.json')
    args = parser.parse_args()
    objects = json.loads(args.objects.read_text())
    ground = next(obj for obj in objects if obj['name'] == 'ground')
    resolution, origin, count = .05, -6., 240
    coordinates = origin + (np.arange(count) + .5) * resolution
    xx, yy = np.meshgrid(coordinates, coordinates)
    pixels = np.zeros((count, count), dtype=np.uint8)
    gx, gy = ground['position'][:2]
    sx, sy = ground['size'][:2]
    pixels[(abs(xx - gx) < sx / 2) & (abs(yy - gy) < sy / 2)] = 254
    for obj in objects:
        if obj['classification'] in ('floor','floor_noise','ceiling'):
            continue
        x, y = obj['position'][:2]
        sx, sy = obj['size'][:2]
        # Half-cell coverage keeps the thin post and nearby 4-cm-wide object.
        occupied = box_coverage(xx,yy,x,y,sx,sy,resolution)
        pixels[occupied] = 0
    prefix = args.out.resolve()
    prefix.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.flipud(pixels)).save(str(prefix) + '.pgm')
    metadata = {'image': prefix.name + '.pgm', 'resolution': resolution,
                'origin': [origin, origin, 0.], 'negate': 0,
                'occupied_thresh': .65, 'free_thresh': .196}
    Path(str(prefix) + '.yaml').write_text(yaml.safe_dump(metadata))
    print(str(prefix) + '.yaml')


if __name__ == '__main__':
    main()
