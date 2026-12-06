#!/usr/bin/env python3
"""Plot Philup's saved waypoints over its map; no ROS or display required."""
import argparse
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.transforms import Affine2D
from PIL import Image
import yaml


def main():
    default = Path.home() / 'ros2_ws/src/philup_clean/map'
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, default=default / 'map.yaml', help='Map YAML file')
    parser.add_argument('--waypoints', type=Path, default=default / 'waypoints.json')
    parser.add_argument('--output', type=Path, default=default / 'waypoints_plot.png')
    args = parser.parse_args()
    with args.map.open() as f:
        metadata = yaml.safe_load(f)
    image_path = Path(metadata['image']).expanduser()
    if not image_path.is_absolute():
        image_path = args.map.parent / image_path
    with Image.open(image_path) as image:
        image = image.convert('L')
        width, height = image.size
        image.load()
    with args.waypoints.open() as f:
        points = json.load(f)
    if not isinstance(points, list) or not points:
        raise ValueError('waypoints.json must contain a nonempty list of waypoints')
    xs = [float(p['x']) for p in points]
    ys = [float(p['y']) for p in points]
    res = float(metadata['resolution'])
    ox, oy, yaw = map(float, metadata['origin'])
    if res <= 0 or not all(math.isfinite(v) for v in xs + ys + [res, ox, oy, yaw]):
        raise ValueError('Map and waypoint coordinates must be finite, with positive resolution')
    fig, ax = plt.subplots(figsize=(10, 9))
    transform = Affine2D().rotate(yaw).translate(ox, oy) + ax.transData
    ax.imshow(image, cmap='gray', vmin=0, vmax=255, origin='upper',
              extent=(0, width * res, 0, height * res), transform=transform, zorder=0)
    corners = [(ox + math.cos(yaw)*x - math.sin(yaw)*y,
                oy + math.sin(yaw)*x + math.cos(yaw)*y)
               for x, y in [(0,0), (width*res,0), (0,height*res), (width*res,height*res)]]
    ax.plot(xs, ys, color='tab:blue', linewidth=1, alpha=.65, label='Waypoint order (straight lines)', zorder=1)
    ax.scatter(xs, ys, s=25, color='tab:blue', zorder=2, label='Waypoints')
    ax.scatter([xs[0]], [ys[0]], s=90, marker='s', color='limegreen', edgecolor='black', label='First waypoint', zorder=3)
    ax.scatter([xs[-1]], [ys[-1]], s=150, marker='*', color='red', edgecolor='black', label='Final waypoint (ramp)', zorder=4)
    for i, (x, y) in enumerate(zip(xs, ys)):
        ax.annotate(str(i), (x, y), xytext=(3, 3), textcoords='offset points', fontsize=8, color='darkblue')
    ax.update_datalim(corners + list(zip(xs, ys)))
    ax.autoscale_view()
    ax.set_aspect('equal')
    ax.set(xlabel='Map x (m)', ylabel='Map y (m)', title='Generated waypoints')
    ax.legend(loc='best', fontsize=8)
    ax.grid(alpha=.15)
    fig.tight_layout()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=180)
    print(f'Saved {len(points)} waypoints to {args.output}')
    print('Straight lines show waypoint order only; Nav2 may plan different paths.')


if __name__ == '__main__':
    main()
