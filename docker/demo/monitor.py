#!/usr/bin/env python3
"""Headless demo monitor: tracks the merged map (/map_server/map_filtered),
drone ground-truth poses and minimum ranger distance, and prints a summary.

Usage: monitor.py <duration_s> <out_prefix> <drone> [<drone> ...]
Stops when <duration_s> (wall) elapsed or when file /tmp/demo_done exists.
"""
import os, sys, time, json
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import LaserScan


class Monitor(Node):
    def __init__(self, drones):
        super().__init__('demo_monitor')
        self.grid = None
        self.paths = {d: [] for d in drones}
        self.min_range = {d: float('inf') for d in drones}
        self.create_subscription(OccupancyGrid, '/map_server/map_filtered', self.grid_cb, 1)
        for d in drones:
            self.create_subscription(PoseStamped, f'/{d}/self_localization/pose',
                                     lambda m, d=d: self.pose_cb(d, m), qos_profile_sensor_data)
            self.create_subscription(LaserScan, f'/{d}/sensor_measurements/lidar/scan',
                                     lambda m, d=d: self.scan_cb(d, m), qos_profile_sensor_data)

    def grid_cb(self, m):
        self.grid = m

    def pose_cb(self, d, m):
        p = m.pose.position
        if not self.paths[d] or np.hypot(p.x - self.paths[d][-1][0], p.y - self.paths[d][-1][1]) > 0.05:
            self.paths[d].append((p.x, p.y, p.z))

    def scan_cb(self, d, m):
        # only count while flying (z > 0.5)
        if self.paths[d] and self.paths[d][-1][2] > 0.5:
            r = [x for x in m.ranges if np.isfinite(x) and x > m.range_min]
            if r:
                self.min_range[d] = min(self.min_range[d], min(r))

    def stats(self):
        if self.grid is None:
            return None
        g = np.array(self.grid.data, dtype=np.int16)
        res = self.grid.info.resolution
        known = int((g != -1).sum())
        return dict(explored_m2=known * res * res,
                    explored_pct=100.0 * known / g.size,
                    free_m2=int((g == 0).sum()) * res * res,
                    occupied_m2=int((g == 100).sum()) * res * res,
                    grid_m2=g.size * res * res)


def main():
    duration, out = float(sys.argv[1]), sys.argv[2]
    drones = sys.argv[3:]
    rclpy.init()
    n = Monitor(drones)
    t0 = time.time(); last = 0
    while rclpy.ok() and time.time() - t0 < duration and not os.path.exists('/tmp/demo_done'):
        rclpy.spin_once(n, timeout_sec=0.2)
        if time.time() - last > 15:
            last = time.time(); s = n.stats()
            if s:
                print(f"[monitor] t={time.time()-t0:5.0f}s explored {s['explored_m2']:.2f} m2 "
                      f"({s['explored_pct']:.1f}% of grid)", flush=True)
    s = n.stats() or {}
    s['path_length_m'] = {d: float(sum(np.hypot(np.diff([p[0] for p in v]), np.diff([p[1] for p in v]))))
                          if len(v) > 1 else 0.0 for d, v in n.paths.items()}
    s['min_ranger_dist_m'] = n.min_range
    s['wall_time_s'] = time.time() - t0
    json.dump(s, open(out + '_summary.json', 'w'), indent=1)
    if n.grid is not None:
        g = np.array(n.grid.data, dtype=np.int16).reshape(n.grid.info.height, n.grid.info.width)
        np.save(out + '_map.npy', g)
        try:
            import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
            img = np.full(g.shape, 0.5); img[g == 0] = 1.0; img[g == 100] = 0.0
            o = n.grid.info.origin.position; r = n.grid.info.resolution
            ext = [o.x, o.x + g.shape[1] * r, o.y, o.y + g.shape[0] * r]
            plt.figure(figsize=(6, 6)); plt.imshow(img, cmap='gray', origin='lower', extent=ext)
            for d, v in n.paths.items():
                if v: plt.plot([p[0] for p in v], [p[1] for p in v], lw=1.5, label=d)
            plt.legend(); plt.title(f"explored {s.get('explored_m2', 0):.1f} m2")
            plt.savefig(out + '_map.png', dpi=100)
        except Exception as e:  # noqa
            print('[monitor] plot failed:', e)
    print('[monitor] SUMMARY ' + json.dumps(s), flush=True)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
