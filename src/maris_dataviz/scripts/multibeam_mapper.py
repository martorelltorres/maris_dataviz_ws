#!/usr/bin/env python3
"""Incremental bathymetry from multibeam swaths.

Each swath (PointCloud2 in the sonar frame) is transformed to the world
frame at its timestamp and binned on a regular grid (running mean depth per
cell with outlier rejection). Small gaps without soundings are filled from
the surrounding cells. The grid is split in tiles; tiles that changed are
re-published as hill-shaded, depth-coloured TRIANGLE_LIST markers. The live
swath fan (sonar -> soundings) is also drawn.

Two more products of the same swaths:
- ~points: the raw soundings in the world frame (PointCloud2 with an
  `intensity` field and an `rgb` field coloured like the backscatter
  mosaic), published as incremental chunks of new soundings;
  display them with a long decay time to accumulate them. Thinned by
  ~points_swath_decimation (swaths) and ~points_beam_decimation (beams).
- ~backscatter: mosaic of the acoustic return intensity, gridded like the
  bathymetry (mean per cell, same gap filling) and draped slightly above
  it with the BACKSCATTER_LUT colours. Intensities are normalised by beam angle (running mean
  per 1 degree bin), which removes the across-track brightness trend.
"""

import threading
import time

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Point
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

from maris_dataviz.common import BACKSCATTER_LUT, BATHY_LUT, BathyGrid, SwathQueue, apply_lut


class MultibeamMapper(object):
    def __init__(self):
        self.world = rospy.get_param('~world_frame', 'world')
        self.period = float(rospy.get_param('~publish_period', 1.0))
        self.decimate = int(rospy.get_param('~swath_decimation', 1))
        self.sun = np.array(rospy.get_param('~sun_direction', [-0.5, 0.5, 0.7]), dtype=np.float64)
        self.sun /= np.linalg.norm(self.sun)
        self.grid = BathyGrid(cell=float(rospy.get_param('~cell_size', 0.25)),
                              tile_cells=int(rospy.get_param('~tile_cells', 64)),
                              outlier=float(rospy.get_param('~outlier_threshold', 0.8)),
                              min_count=int(rospy.get_param('~min_count', 2)),
                              fill_radius=float(rospy.get_param('~fill_radius', 1.0)))

        self.bs_grid = BathyGrid(cell=self.grid.cell, tile_cells=self.grid.n, outlier=np.inf, min_count=1,
                                 fill_radius=self.grid.fill_radius)
        self.bs_lift = float(rospy.get_param('~backscatter_lift', 0.02))
        self.pts_swath_dec = max(1, int(rospy.get_param('~points_swath_decimation', 4)))
        self.pts_beam_dec = max(1, int(rospy.get_param('~points_beam_decimation', 2)))
        self.ang_sum = np.zeros(181)
        self.ang_cnt = np.zeros(181)
        self.new_pts = []
        self.n_ready = 0
        self.irange = None

        self.tf = tf2_ros.Buffer(cache_time=rospy.Duration(60))
        tf2_ros.TransformListener(self.tf)
        self.swaths = SwathQueue(self.tf, self.world, float(rospy.get_param('~max_range', 40.0)),
                                 fields=('intensity',))
        self.dirty = set()
        self.bs_dirty = set()
        self.dirty_lock = threading.Lock()
        self.zrange = None
        self.n_swaths = 0
        self.last_fan = rospy.Time(0)

        self.pub = rospy.Publisher('~bathymetry', MarkerArray, queue_size=2)
        self.pub_fan = rospy.Publisher('~swath_fan', Marker, queue_size=1)
        self.pub_bs = rospy.Publisher('~backscatter', MarkerArray, queue_size=2)
        self.pub_pts = rospy.Publisher('~points', PointCloud2, queue_size=5)
        rospy.Subscriber('multibeam', PointCloud2, self.on_cloud, queue_size=1000, buff_size=2 ** 24)
        threading.Thread(target=self.process_loop, daemon=True).start()
        threading.Thread(target=self.publish_loop, daemon=True).start()

    # ------------------------------------------------------------------
    def on_cloud(self, msg):
        self.n_swaths += 1
        if self.decimate > 1 and self.n_swaths % self.decimate:
            return
        self.swaths.add(msg)

    def process_loop(self):
        while not rospy.is_shutdown():
            time.sleep(0.05)
            ready = self.swaths.pop_ready()
            if not ready:
                continue
            dirty = self.grid.accumulate(np.concatenate([w for _, _, w, _ in ready]))
            bs, pts = [], []
            for msg, p, w, val in ready:
                self.n_ready += 1
                inten = self.normalise(p, val[:, 0])
                ok = np.isfinite(inten)
                bs.append(np.column_stack([w[ok, :2], inten[ok]]))
                if self.n_ready % self.pts_swath_dec == 0:
                    pts.append(np.column_stack([w, inten])[ok][::self.pts_beam_dec])
            bs_dirty = self.bs_grid.accumulate(np.concatenate(bs)) if bs else set()
            with self.dirty_lock:
                self.dirty |= dirty
                self.bs_dirty |= bs_dirty
                self.new_pts += pts
            msg, p, _, _ = ready[-1]
            self.publish_fan(msg, p)

    def normalise(self, p, inten):
        """Intensity divided by its running mean at the same beam angle
        (1 degree bins), times the overall mean: removes the across-track
        trend of the raw return strength."""
        b = np.clip(np.round(np.degrees(np.arctan2(p[:, 0], -p[:, 2]))).astype(int) + 90, 0, 180)
        good = np.isfinite(inten) & (inten > 0)
        np.add.at(self.ang_sum, b[good], inten[good])
        np.add.at(self.ang_cnt, b[good], 1)
        mean_b = self.ang_sum[b] / np.maximum(self.ang_cnt[b], 1)
        overall = self.ang_sum.sum() / max(self.ang_cnt.sum(), 1)
        out = np.where(good & (self.ang_cnt[b] >= 20), inten / np.maximum(mean_b, 1e-6) * overall, np.nan)
        return out

    def publish_fan(self, msg, p):
        now = msg.header.stamp
        if (now - self.last_fan).to_sec() < 0.1 and now >= self.last_fan:
            return
        self.last_fan = now
        m = Marker()
        m.header.frame_id = msg.header.frame_id
        m.header.stamp = now
        m.ns, m.id = 'swath_fan', 0
        m.type = Marker.TRIANGLE_LIST
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 1.0
        m.color = ColorRGBA(0.3, 0.9, 1.0, 0.18)
        # Fan: triangles between the sonar head and consecutive soundings.
        q = p[np.argsort(np.arctan2(p[:, 0], -p[:, 2]))][::2]
        o = Point(0, 0, 0)
        for a, b in zip(q[:-1], q[1:]):
            if np.linalg.norm(a - b) < 2.0:
                m.points += [o, Point(*a), Point(*b)]
        self.pub_fan.publish(m)

    # ------------------------------------------------------------------
    def publish_loop(self):
        while not rospy.is_shutdown():
            time.sleep(self.period)  # wall clock: keeps refreshing at any playback rate
            try:
                self.publish_dirty()
            except Exception as e:  # noqa
                rospy.logwarn_throttle(5, 'multibeam_mapper: %s', e)

    def update_zrange(self):
        z = self.grid.valid_heights()
        if len(z) == 0:
            return False
        lo, hi = np.percentile(z, 2), np.percentile(z, 98)
        if hi - lo < 0.5:
            hi = lo + 0.5
        if self.zrange is None or abs(lo - self.zrange[0]) > 0.15 * (self.zrange[1] - self.zrange[0]) \
                or abs(hi - self.zrange[1]) > 0.15 * (self.zrange[1] - self.zrange[0]):
            self.zrange = (lo, hi)
            return True
        return False

    def publish_dirty(self):
        self.publish_points()
        self.publish_backscatter()
        with self.dirty_lock:
            keys, self.dirty = self.dirty, set()
        if self.update_zrange():
            keys = set(self.grid.tiles.keys())  # recolour everything
        if not keys or self.zrange is None:
            return
        keys = self.with_neighbours(keys)
        arr = MarkerArray()
        for key in keys:
            m = self.tile_marker(key)
            if m is not None:
                arr.markers.append(m)
        if arr.markers:
            self.pub.publish(arr)

    def with_neighbours(self, keys):
        """Hole filling and smoothing reach into neighbour tiles: refresh them too."""
        return {(ti + di, tj + dj) for (ti, tj) in keys for di in (-1, 0, 1) for dj in (-1, 0, 1)
                if (ti + di, tj + dj) in self.grid.tiles}

    def publish_points(self):
        if self.irange is None:
            return  # keep the soundings until their colour range is known
        with self.dirty_lock:
            chunks, self.new_pts = self.new_pts, []
        if not chunks:
            return
        a = np.concatenate(chunks)
        # Same 2-98 % range as the backscatter mosaic (colours and intensity).
        lo, hi = self.irange
        a[:, 3] = np.clip(a[:, 3], lo, hi)
        c = (apply_lut(BACKSCATTER_LUT, (a[:, 3] - lo) / (hi - lo)) * 255).astype(np.uint32)
        packed = ((c[:, 0] << 16) | (c[:, 1] << 8) | c[:, 2]).view(np.float32)
        a = np.column_stack([a.astype(np.float32), packed])
        msg = PointCloud2()
        msg.header.frame_id = self.world
        msg.header.stamp = rospy.Time.now()
        msg.height, msg.width = 1, len(a)
        msg.fields = [PointField(name, 4 * i, PointField.FLOAT32, 1)
                      for i, name in enumerate(('x', 'y', 'z', 'intensity', 'rgb'))]
        msg.point_step, msg.row_step = 20, 20 * len(a)
        msg.is_dense = True
        msg.data = a.tobytes()
        self.pub_pts.publish(msg)

    def update_irange(self):
        with self.bs_grid.lock:
            v = [t.sum[t.cnt > 0] / t.cnt[t.cnt > 0] for t in self.bs_grid.tiles.values()]
        v = np.concatenate([x for x in v if len(x)] or [np.zeros(0)])
        if len(v) < 100:
            return False
        lo, hi = np.percentile(v, 2), np.percentile(v, 98)
        hi = max(hi, lo + 1e-3)
        if self.irange is None or abs(lo - self.irange[0]) > 0.1 * (self.irange[1] - self.irange[0]) \
                or abs(hi - self.irange[1]) > 0.1 * (self.irange[1] - self.irange[0]):
            self.irange = (lo, hi)
            return True
        return False

    def publish_backscatter(self):
        with self.dirty_lock:
            keys, self.bs_dirty = self.bs_dirty, set()
        if self.update_irange():
            keys = set(self.bs_grid.tiles.keys())
        if not keys or self.irange is None:
            return
        arr = MarkerArray()
        for key in self.with_neighbours(keys):
            m = self.backscatter_marker(key)
            if m is not None:
                arr.markers.append(m)
        if arr.markers:
            self.pub_bs.publish(arr)

    def backscatter_marker(self, key):
        n = self.grid.n
        ti, tj = key
        Z = self.grid.heights_box(ti * n, tj * n, n + 1, n + 1)
        V = self.bs_grid.heights_box(ti * n, tj * n, n + 1, n + 1)
        valid = np.isfinite(Z) & np.isfinite(V)
        lo, hi = self.irange
        rgb = apply_lut(BACKSCATTER_LUT, np.nan_to_num((V - lo) / (hi - lo)))
        return self.mesh_marker(key, Z + self.bs_lift, valid, rgb, 'backscatter')

    def mesh_marker(self, key, Z, valid, rgb, ns):
        """TRIANGLE_LIST over the (n+1) x (n+1) vertex grid of a tile:
        quads with all four corners valid, split in two triangles."""
        n, cell = self.grid.n, self.grid.cell
        ti, tj = key
        X = (ti * n + np.arange(n + 1) + 0.5) * cell
        Y = (tj * n + np.arange(n + 1) + 0.5) * cell
        q = valid[:-1, :-1] & valid[1:, :-1] & valid[:-1, 1:] & valid[1:, 1:]
        ii, jj = np.nonzero(q)
        if len(ii) == 0:
            return None
        corners = np.stack([np.stack([ii, jj], 1), np.stack([ii + 1, jj], 1), np.stack([ii + 1, jj + 1], 1),
                            np.stack([ii, jj], 1), np.stack([ii + 1, jj + 1], 1), np.stack([ii, jj + 1], 1)], 1)
        ci = corners.reshape(-1, 2)
        px, py, pz = X[ci[:, 0]], Y[ci[:, 1]], Z[ci[:, 0], ci[:, 1]]
        cols = rgb[ci[:, 0], ci[:, 1]]
        m = Marker()
        m.header.frame_id = self.world
        m.ns = ns
        m.id = (ti + 5000) * 10000 + (tj + 5000)
        m.type = Marker.TRIANGLE_LIST
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 1.0
        m.color = ColorRGBA(1, 1, 1, 1)
        m.points = [Point(a, b, cz) for a, b, cz in zip(px.tolist(), py.tolist(), pz.tolist())]
        m.colors = [ColorRGBA(r, g, b, 1.0) for r, g, b in cols.tolist()]
        return m

    def tile_marker(self, key):
        n, cell = self.grid.n, self.grid.cell
        ti, tj = key
        # (n+1) x (n+1) vertex grid (shares its last row/column with the
        # neighbours) plus one extra cell around for the gradients.
        Z = self.grid.heights_box(ti * n - 1, tj * n - 1, n + 3, n + 3)
        valid = np.isfinite(Z)
        if valid[1:-1, 1:-1].sum() < 3:
            return None
        gx, gy = np.gradient(np.where(valid, Z, np.nanmean(Z)), cell)
        Z, valid, gx, gy = Z[1:-1, 1:-1], valid[1:-1, 1:-1], gx[1:-1, 1:-1], gy[1:-1, 1:-1]
        # Hillshade from grid normals.
        nrm = np.stack([-gx, -gy, np.ones_like(gx)], -1)
        nrm /= np.linalg.norm(nrm, axis=-1, keepdims=True)
        shade = np.clip(0.35 + 0.75 * nrm.dot(self.sun), 0.0, 1.0)
        lo, hi = self.zrange
        rgb = apply_lut(BATHY_LUT, (Z - lo) / (hi - lo)) * shade[..., None]

        return self.mesh_marker(key, Z, valid, rgb, 'bathymetry')


if __name__ == '__main__':
    rospy.init_node('multibeam_mapper')
    MultibeamMapper()
    rospy.spin()
