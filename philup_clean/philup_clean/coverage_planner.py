import rclpy
from rclpy.node import Node
from PIL import Image
import numpy as np
import yaml
import json
import os
import math
from scipy.ndimage import binary_erosion


class CoveragePlanner(Node):
    def __init__(self):
        super().__init__('coverage_planner')

        self.declare_parameter('map_path', '')
        self.declare_parameter('output_path', '')
        self.declare_parameter('robot_width', 0.34)
        self.declare_parameter('obstacle_clearance', 0.3)
        self.declare_parameter('ramp_file', '')
        # Max straight-run length between sweeping waypoints. Larger = fewer
        # points. Only long runs get split, and only along free cells.
        self.declare_parameter('waypoint_spacing', 1.0)
        # Drop consecutive waypoints closer than this (kills degenerate
        # duplicates from short runs; raise it to merge tight turn corners).
        self.declare_parameter('min_waypoint_spacing', 0.1)

        map_path    = self.get_parameter('map_path').get_parameter_value().string_value
        output_path = self.get_parameter('output_path').get_parameter_value().string_value
        robot_width = self.get_parameter('robot_width').get_parameter_value().double_value
        clearance   = self.get_parameter('obstacle_clearance').get_parameter_value().double_value
        ramp_file = self.get_parameter('ramp_file').get_parameter_value().string_value
        waypoint_spacing = self.get_parameter('waypoint_spacing').get_parameter_value().double_value
        min_waypoint_spacing = self.get_parameter('min_waypoint_spacing').get_parameter_value().double_value
        if not ramp_file:
            raise ValueError('Set ramp_file to the saved map-frame ramp pose JSON')
        with open(os.path.expanduser(ramp_file)) as f:
            ramp = json.load(f)
        if ramp.get('frame_id') != 'map':
            raise ValueError('Ramp pose must be in the map frame')
        ramp_x, ramp_y, ramp_yaw = (float(ramp[k]) for k in ('x', 'y', 'yaw'))
        if not all(np.isfinite(v) for v in (ramp_x, ramp_y, ramp_yaw)):
            raise ValueError('Ramp pose must contain finite x, y, yaw')

        if not map_path:
            self.get_logger().error('No map_path provided')
            return

        waypoints = self.generate_path(map_path, robot_width, clearance, ramp_x, ramp_y,
                                       ramp_yaw, waypoint_spacing, min_waypoint_spacing)

        if output_path:
            os.makedirs(os.path.dirname(output_path), exist_ok=True)
            with open(output_path, 'w') as f:
                json.dump(waypoints, f, indent=2)
            self.get_logger().info(f'Saved {len(waypoints)} waypoints to {output_path}')
        else:
            self.get_logger().warn('No output_path provided')

    def generate_path(self, map_path, robot_width, clearance, ramp_x, ramp_y, ramp_yaw,
                      waypoint_spacing=1.0, min_waypoint_spacing=0.1):
        yaml_path = map_path.replace('.pgm', '.yaml')
        with open(yaml_path, 'r') as f:
            meta = yaml.safe_load(f)

        resolution = float(meta['resolution'])
        ox, oy, map_yaw = map(float, meta['origin'])
        if resolution <= 0 or robot_width <= 0 or clearance < 0:
            raise ValueError('Resolution and robot width must be positive; clearance nonnegative')
        if waypoint_spacing <= 0 or min_waypoint_spacing < 0:
            raise ValueError('waypoint_spacing must be positive; min_waypoint_spacing nonnegative')
        if meta.get('mode', 'trinary') != 'trinary':
            raise ValueError('This planner requires a trinary occupancy map')
        free_thresh = float(meta.get('free_thresh', 0.196))
        data = np.array(Image.open(map_path).convert('L'))
        height, width = data.shape
        occupied_probability = data / 255.0 if meta.get('negate', 0) else 1.0 - data / 255.0
        # Conventional saved-map gray must remain unknown in map_server too.
        gray_probability = 205 / 255.0 if meta.get('negate', 0) else 1.0 - 205 / 255.0
        if np.any(data == 205) and gray_probability < free_thresh:
            raise ValueError('Map threshold treats gray (205) as free. Set map.yaml free_thresh to 0.196.')
        free_mask = occupied_probability < free_thresh
        # Preserve clearance as a CENTER-to-obstacle distance, with a radius minimum.
        center_clearance = max(clearance, robot_width / 2.0)
        if clearance < robot_width / 2.0:
            self.get_logger().warn('Clearance below robot radius; using robot_width / 2 instead')
        cells = max(1, math.ceil(center_clearance / resolution))
        # Disk structuring element gives radial (Euclidean) clearance. A square
        # over-erodes diagonally by sqrt(2), which bites hardest on angled walls.
        yy, xx = np.ogrid[-cells:cells + 1, -cells:cells + 1]
        disk = xx**2 + yy**2 <= cells**2
        safe_mask = binary_erosion(free_mask, structure=disk, border_value=0)
        cols, rows = np.meshgrid(np.arange(width), np.arange(height))
        lx = (cols + 0.5) * resolution
        ly = (height - rows - 0.5) * resolution
        wx = ox + math.cos(map_yaw)*lx - math.sin(map_yaw)*ly
        wy = oy + math.sin(map_yaw)*lx + math.cos(map_yaw)*ly
        safe_mask[(abs(wx-ramp_x) <= 0.35) & (abs(wy-ramp_y) <= 0.35)] = False

        # Align the sweep to the room's long axis (principal axis of the free
        # space) instead of the image grid, so rows run parallel to the walls.
        sy, sx = np.nonzero(safe_mask)
        if not len(sx):
            raise ValueError('No free cells remain after applying clearance')
        pts = np.column_stack([sx, sy]).astype(float)
        centroid = pts.mean(0)
        _, _, vt = np.linalg.svd(pts - centroid, full_matrices=False)
        d_col, d_row = vt[0]            # dominant axis, image coords (col, row)
        n_col, n_row = -d_row, d_col    # perpendicular, sets the sweep spacing
        rel = pts - centroid
        t_proj = rel[:, 0]*d_col + rel[:, 1]*d_row   # along the sweep axis
        s_proj = rel[:, 0]*n_col + rel[:, 1]*n_row   # across it (row to row)
        t_min, t_max = float(t_proj.min()), float(t_proj.max())
        s_min, s_max = float(s_proj.min()), float(s_proj.max())
        row_step = max(1, int(robot_width / resolution))
        # Heading along the dominant axis, taken back into the world frame
        # (image row increases downward, hence -d_row).
        heading_axis = map_yaw + math.atan2(-d_row, d_col)
        seg_spacing_cells = max(1.0, waypoint_spacing / resolution)

        waypoints = [dict(x=ramp_x, y=ramp_y, yaw=ramp_yaw, action='none')]
        forward = True
        row_count = 0
        s = s_min
        while s <= s_max:
            ts = np.arange(t_min, t_max + 1.0)
            scols = np.rint(centroid[0] + ts*d_col + s*n_col).astype(int)
            srows = np.rint(centroid[1] + ts*d_row + s*n_row).astype(int)
            valid = (scols >= 0) & (scols < width) & (srows >= 0) & (srows < height)
            free = np.zeros(len(ts), dtype=bool)
            free[valid] = safe_mask[srows[valid], scols[valid]]
            idx = np.flatnonzero(free)
            if len(idx):
                # Keep separate free runs separate instead of sweeping through gaps.
                segments = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
                if not forward:
                    segments = segments[::-1]
                heading = heading_axis + (0.0 if forward else math.pi)
                heading = math.atan2(math.sin(heading), math.cos(heading))
                for segment in segments:
                    a, b = (segment[0], segment[-1]) if forward else (segment[-1], segment[0])
                    # a..b are contiguous free samples (no gaps), so every
                    # interpolated point here lands in safe_mask. Only long runs
                    # get split; transits between runs get no intermediates.
                    n_int = max(1, int(math.ceil(abs(b - a) / seg_spacing_cells)))
                    for j, kf in enumerate(np.linspace(a, b, n_int + 1)):
                        k = int(round(kf))
                        r, c = int(srows[k]), int(scols[k])
                        action = 'none' if j == 0 else 'sweeping'
                        waypoints.append(dict(x=float(wx[r, c]), y=float(wy[r, c]),
                                              yaw=heading, action=action))
                forward = not forward
                row_count += 1
            s += row_step
        if not row_count:
            raise ValueError('No sweep rows remain after applying clearance')

        # Drop consecutive waypoints closer than min_waypoint_spacing.
        pruned = [waypoints[0]]
        for wp in waypoints[1:]:
            if math.hypot(wp['x'] - pruned[-1]['x'], wp['y'] - pruned[-1]['y']) < min_waypoint_spacing:
                continue
            pruned.append(wp)
        waypoints = pruned

        waypoints.append(dict(x=ramp_x, y=ramp_y, yaw=ramp_yaw, action='dropoff'))
        self.get_logger().info(f'Generated {len(waypoints)} waypoints across {row_count} rows')
        return waypoints


def main(args=None):
    rclpy.init(args=args)
    node = CoveragePlanner()
    node.destroy_node()
    rclpy.shutdown()
