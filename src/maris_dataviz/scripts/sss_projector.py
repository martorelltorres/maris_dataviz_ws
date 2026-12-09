#!/usr/bin/env python3
"""Project side-scan sonar pings onto the seafloor.

Every port/starboard ping pair is slant-range corrected with the vehicle
altitude (flat-seafloor assumption), resampled on a uniform ground-range
grid, gain-normalised (running across-track mean) and colour-mapped.
Batches of consecutive pings become textured Collada strips placed along
the vehicle track, building a georeferenced SSS mosaic. A scrolling
waterfall image is also published.

With ~mosaic: fused the pings are instead fused on a world grid of
~fused_cell metres: every cell keeps the samples nearest to the track of all
the pings that saw it (highest resolution, least distortion; the samples of
the same cell and of pings at a similar distance to the track are averaged), outside the
nadir zone (ground range below ~nadir_factor x altitude, used only where
nothing else covers the seafloor), so
overlapping lines do not cover each other, and pings taken while turning
faster than ~max_turn_rate (deg/s), dropouts (stretches of a ping much
darker than the same stretch of the previous pings; acoustic shadows are
kept) and samples beyond ~fused_range metres from the track (0: whole
range) are left out. The grid is published in
square chunks of ~fused_chunk cells, as meshes over the parts with data,
refreshed every ~fused_period seconds.
"""

import math
import os
import threading

import cv2
import numpy as np
import rospy
import tf2_ros
from sensor_msgs.msg import Image, Range
from visualization_msgs.msg import Marker, MarkerArray

from maris_dataviz.common import (SSS_LUT, ScalarBuffer, apply_lut, decode_any, grid_triangles,
                                  make_cache_dir, write_textured_dae)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SSSProjector(object):
    def __init__(self):
        self.world = rospy.get_param('~world_frame', 'world')
        self.default_range = float(rospy.get_param('~range', 50.0))
        self.bins = int(rospy.get_param('~ground_bins', 512))
        self.batch = int(rospy.get_param('~pings_per_tile', 40))
        self.gamma = float(rospy.get_param('~gamma', 0.7))
        self.gain = float(rospy.get_param("~gain", 0.3))
        self.ema = float(rospy.get_param('~normalization_rate', 0.01))
        self.lift = float(rospy.get_param('~lift', 0.02))
        self.waterfall_rows = int(rospy.get_param('~waterfall_rows', 500))
        # The Scout MkII driver stores port samples far -> near.
        self.port_reversed = bool(rospy.get_param('~port_reversed', True))
        self.fused = rospy.get_param('~mosaic', 'strips') == 'fused'
        self.cell = float(rospy.get_param('~fused_cell', 0.25))
        self.chunk = int(rospy.get_param('~fused_chunk', 200))
        self.block = int(rospy.get_param('~fused_block', 4))
        self.period = float(rospy.get_param('~fused_period', 2.0))
        self.max_turn = float(rospy.get_param('~max_turn_rate', 4.0))
        self.look_tol = float(rospy.get_param('~look_tolerance', 0.4))  # m of distance to the track
        self.look_max = float(rospy.get_param('~look_max', 6))  # pings averaged at most per cell
        self.fused_range = float(rospy.get_param('~fused_range', 0.0))
        self.nadir_factor = float(rospy.get_param('~nadir_factor', 0.6))
        self.chunks = {}         # (cx, cy) -> FusedChunk
        self.last_yaw, self.turn_rate = None, 0.0
        self.seg_ref = None      # running mean of 4 range stretches per side
        self.last_publish = 0.0

        self.cache = make_cache_dir('sss')
        self.tf = tf2_ros.Buffer(cache_time=rospy.Duration(60))
        tf2_ros.TransformListener(self.tf)
        self.alt = ScalarBuffer()
        self.range = {'port': None, 'starboard': None}
        self.half = {}           # stamp -> {'port': img, 'starboard': img}
        self.profile = None      # running across-track mean, (2, bins)
        self.rows, self.poses = [], []
        self.n_tiles = 0
        self.waterfall = np.zeros((self.waterfall_rows, 2 * self.bins, 3), np.uint8)
        self.last_wf_pub = rospy.Time(0)
        self.queue = []
        self.cv = threading.Condition()

        self.pub_tiles = rospy.Publisher('~mosaic', MarkerArray, queue_size=20)
        self.pub_wf = rospy.Publisher('~waterfall', Image, queue_size=1)
        rospy.Subscriber('altitude', Range, lambda r: self.alt.add(r.header.stamp.to_sec(), r.range), queue_size=100)
        for side in ('port', 'starboard'):
            rospy.Subscriber('sss/' + side, Image, self.on_ping, side, queue_size=200)
            rospy.Subscriber('sss/%s/sss_info' % side, rospy.AnyMsg, self.on_info, side, queue_size=10)
        t = threading.Thread(target=self.loop)
        t.daemon = True
        t.start()

    def on_info(self, msg, side):
        try:
            self.range[side] = float(decode_any(msg).range)
        except Exception:  # noqa
            pass

    def on_ping(self, img, side):
        key = img.header.stamp.to_nsec()
        entry = self.half.setdefault(key, {})
        entry[side] = img
        if len(entry) == 2:
            del self.half[key]
            with self.cv:
                self.queue.append(entry)
                self.cv.notify()
        if len(self.half) > 50:  # drop unmatched halves
            for k in sorted(self.half)[:-10]:
                del self.half[k]

    def loop(self):
        """Process ping pairs once TF covers their timestamp (non-blocking)."""
        while not rospy.is_shutdown():
            if self.fused:
                now = rospy.get_time()
                if now - self.last_publish > self.period or now < self.last_publish:
                    self.last_publish = now
                    self.publish_chunks()
            with self.cv:
                self.cv.wait(0.05)
                if not self.queue:
                    continue
                frame = self.queue[0]['port'].header.frame_id
                try:
                    latest = self.tf.lookup_transform(self.world, frame, rospy.Time(0)).header.stamp
                except Exception:  # noqa  (TF not available yet)
                    continue
                ready = [it for it in self.queue if it['port'].header.stamp <= latest]
                self.queue = [it for it in self.queue if it['port'].header.stamp > latest][-2000:]
            for it in sorted(ready, key=lambda e: e['port'].header.stamp):
                try:
                    self.process(it)
                except Exception as e:  # noqa
                    rospy.logwarn_throttle(5, 'sss_projector: %s', e)

    # ------------------------------------------------------------------
    def ground_resample(self, data, rng, alt):
        """Slant-range samples -> uniform ground-range bins in [0, rng]."""
        n = len(data)
        g = (np.arange(self.bins) + 0.5) * rng / self.bins
        slant = np.sqrt(g * g + alt * alt)
        idx = slant / rng * n - 0.5
        valid = idx < n - 1
        out = np.interp(idx, np.arange(n), data.astype(np.float32))
        out[~valid] = 0.0
        return out, valid

    def process(self, entry):
        stamp = entry['port'].header.stamp
        alt = self.alt.at(stamp.to_sec())
        if alt is None or alt <= 0.0:
            return
        try:
            tr = self.tf.lookup_transform(self.world, entry['port'].header.frame_id, stamp)
        except tf2_ros.ExtrapolationException:
            return  # older than the TF buffer
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException) as e:
            rospy.logwarn_throttle(10, 'sss_projector: TF %s', e)
            return
        sides, valids = [], []
        for side in ('port', 'starboard'):
            msg = entry[side]
            data = np.frombuffer(msg.data, np.uint8 if msg.encoding.endswith('8UC1') or msg.encoding == 'mono8'
                                 else np.uint16)
            if side == 'port' and self.port_reversed:
                data = data[::-1]
            rng = self.range[side] or self.default_range
            s, v = self.ground_resample(data, rng, alt)
            sides.append(s)
            valids.append(v)
        prof = np.stack(sides)
        valid = np.stack(valids)
        # Empirical gain normalisation with a running across-track mean.
        if self.profile is None:
            self.profile = np.maximum(prof, 0.5)
        else:
            self.profile += self.ema * (np.maximum(prof, 0.5) - self.profile)
        norm = prof / (cv2.GaussianBlur(self.profile, (0, 0), sigmaX=3)[:, :] + 1e-3)
        val = np.clip(self.gain * norm, 0.0, 1.0) ** self.gamma
        val[~valid] = 0.0
        # Row layout: port reversed (far port on the left) | starboard.
        row = np.concatenate([val[0, ::-1], val[1]])
        rgb = (apply_lut(SSS_LUT, row) * 255).astype(np.uint8)
        self.update_waterfall(rgb, stamp)

        t = tr.transform.translation
        floor_z = t.z - alt + self.lift
        if self.fused:
            self.fuse(t.x, t.y, floor_z, alt, yaw_of(tr.transform.rotation), stamp.to_sec(), rgb,
                      np.concatenate(self.dropout_mask(val, valid)),
                      self.range['port'] or self.default_range)
            return
        self.rows.append(rgb)
        self.poses.append((t.x, t.y, floor_z, yaw_of(tr.transform.rotation),
                           self.range['port'] or self.default_range))
        if len(self.rows) >= self.batch:
            self.emit_tile()
            # Keep the last ping as the first one of the next strip (seamless).
            self.rows, self.poses = self.rows[-1:], self.poses[-1:]

    def emit_tile(self):
        rows = np.stack(self.rows)                     # (P, 2*bins, 3), RGB
        P = len(self.rows)
        rng = self.poses[0][4]
        # Vertex grid: pings (subsampled) x across-track positions.
        r_idx = np.unique(np.concatenate([np.arange(0, P, 4), [P - 1]]))
        n_cols = 33
        g = np.linspace(-rng, rng, n_cols)            # port negative, starboard positive
        verts, uvs = [], []
        for ri in r_idx:
            x, y, z, yaw, _ = self.poses[ri]
            # yaw is the heading of the bow about the z-up world axis, so
            # starboard is the heading rotated -90 deg.
            sx, sy = math.cos(yaw - math.pi / 2), math.sin(yaw - math.pi / 2)
            for gc in g:
                verts.append((x + gc * sx, y + gc * sy, z + 0.002 * (self.n_tiles % 20)))
                uvs.append(((gc + rng) / (2 * rng), 1.0 - (ri + 0.5) / P))
        tris = grid_triangles(len(r_idx), n_cols)
        idx = self.n_tiles
        self.n_tiles += 1
        name = 'sss_%05d' % idx
        cv2.imwrite(os.path.join(self.cache, name + '.png'), cv2.cvtColor(rows, cv2.COLOR_RGB2BGR))
        dae = os.path.join(self.cache, name + '.dae')
        write_textured_dae(dae, np.array(verts), np.array(uvs), tris, name + '.png')
        m = Marker()
        m.header.frame_id = self.world
        m.ns, m.id = 'sss_mosaic', idx
        m.type = Marker.MESH_RESOURCE
        m.mesh_resource = 'file://' + dae
        m.mesh_use_embedded_materials = True
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 1.0
        self.pub_tiles.publish(MarkerArray(markers=[m]))

    # ------------------------------------------------------------ fused
    def dropout_mask(self, val, valid):
        """Row-layout validity without the dropout stretches of this ping."""
        n = 4
        seg = val[:, :self.bins // n * n].reshape(2, n, -1).mean(axis=2)
        if self.seg_ref is None:
            self.seg_ref = np.maximum(seg, 1e-3)
        drop = seg < 0.25 * self.seg_ref
        self.seg_ref += 0.02 * (np.maximum(seg, 1e-3) - self.seg_ref)
        ok = valid.copy()
        for side in range(2):
            for k in np.nonzero(drop[side])[0]:
                ok[side, k * (self.bins // n):(k + 1) * (self.bins // n)] = False
        return [ok[0, ::-1], ok[1]]

    def fuse(self, x, y, z, alt, yaw, t, rgb, valid, rng):
        """Write the samples of one ping where they beat the grid content."""
        if self.last_yaw is not None and t > self.last_yaw[1]:
            dyaw = math.atan2(math.sin(yaw - self.last_yaw[0]), math.cos(yaw - self.last_yaw[0]))
            rate = abs(math.degrees(dyaw)) / (t - self.last_yaw[1])
            self.turn_rate += 0.2 * (rate - self.turn_rate)  # smoothed over a few pings
        self.last_yaw = (yaw, t)
        if self.turn_rate > self.max_turn:
            return
        g = (np.arange(self.bins) + 0.5) * rng / self.bins
        gs = np.concatenate([-g[::-1], g])             # port negative, starboard positive
        sx, sy = math.cos(yaw - math.pi / 2), math.sin(yaw - math.pi / 2)
        ix = np.floor((x + gs * sx) / self.cell).astype(np.int64)
        iy = np.floor((y + gs * sy) / self.cell).astype(np.int64)
        prio = np.abs(gs)
        if self.fused_range > 0:
            valid = valid & (prio <= self.fused_range)
        prio = np.where(prio < self.nadir_factor * alt, prio + 1e3, prio)  # nadir: last resort
        ix, iy, prio, rgb = ix[valid], iy[valid], prio[valid], rgb[valid].astype(np.float32)
        if not len(ix):
            return
        # Samples of this ping falling in the same cell (the grid is coarser
        # than the sonar bins) are averaged instead of keeping one of them.
        x0, y0 = ix.min(), iy.min()
        h = int(iy.max() - y0) + 1
        _, first, inv = np.unique((ix - x0) * h + (iy - y0), return_index=True, return_inverse=True)
        n = np.bincount(inv).astype(np.float32)
        rgb = np.stack([np.bincount(inv, rgb[:, c]) for c in range(3)], 1) / n[:, None]
        pmin = np.full(len(n), np.inf)
        np.minimum.at(pmin, inv, prio)
        prio = pmin
        ix, iy = ix[first], iy[first]
        cx, cy = ix // self.chunk, iy // self.chunk
        for key in set(zip(cx.tolist(), cy.tolist())):
            sel = (cx == key[0]) & (cy == key[1])
            ch = self.chunks.get(key)
            if ch is None:
                ch = self.chunks[key] = FusedChunk(self.chunk, len(self.chunks))
            lx, ly = ix[sel] - key[0] * self.chunk, iy[sel] - key[1] * self.chunk
            p, c = prio[sel], rgb[sel]
            cur = ch.prio[ly, lx]
            tol = self.look_tol + 0.1 * np.where(np.isfinite(cur), cur, 0.0)
            new = p < cur - tol                         # clearly nearer to the track: replace
            same = (~new) & (np.abs(p - cur) <= tol)    # same look: running mean (less speckle)
            if new.any():
                ch.prio[ly[new], lx[new]] = p[new]
                ch.rgb[ly[new], lx[new]] = c[new]
                ch.w[ly[new], lx[new]] = 1.0
                ch.z[ly[new], lx[new]] = z
            if same.any():
                yy, xx = ly[same], lx[same]
                w = np.minimum(ch.w[yy, xx] + 1.0, self.look_max)
                ch.rgb[yy, xx] += (c[same] - ch.rgb[yy, xx]) / w[:, None]
                ch.w[yy, xx] = w
                ch.prio[yy, xx] = np.minimum(ch.prio[yy, xx], p[same])
                ch.z[yy, xx] = z
            if new.any() or same.any():
                ch.dirty = True

    def publish_chunks(self):
        markers = []
        for key, ch in self.chunks.items():
            if ch.dirty:
                ch.dirty = False
                m = self.chunk_marker(key, ch)
                if m is not None:
                    markers.append(m)
        if markers:
            self.pub_tiles.publish(MarkerArray(markers=markers))

    def chunk_marker(self, key, ch):
        C, B = self.chunk, self.block
        have = np.isfinite(ch.prio)
        # Texture: cells without data take the colour of a neighbour, so
        # small holes and the edges of the blocks with data are not black.
        img = np.clip(ch.rgb + 0.5, 0, 255).astype(np.uint8)
        filled = have.copy()
        for _ in range(3):  # up to 3 cells: small holes between far-range samples
            grow = cv2.dilate(img, np.ones((3, 3), np.uint8))
            img = np.where(filled[:, :, None], img, grow)
            filled = cv2.dilate(filled.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        img = img[::-1]   # image row 0 = north
        # One quad per block of B x B cells with data. Corner heights are the
        # mean seafloor height of the blocks around them, so the surface is
        # continuous although overlapping lines measure slightly different
        # heights.
        nb = C // B
        cnt = have.reshape(nb, B, nb, B).sum(axis=(1, 3))
        zsum = np.where(have, ch.z, 0.0).reshape(nb, B, nb, B).sum(axis=(1, 3))
        by, bx = np.nonzero(cnt)
        if not len(bx):
            return None
        zpad = np.zeros((nb + 2, nb + 2))
        npad = np.zeros((nb + 2, nb + 2))
        zpad[1:-1, 1:-1] = np.where(cnt > 0, zsum / np.maximum(cnt, 1), 0.0)
        npad[1:-1, 1:-1] = cnt > 0
        # corner (i, j) touches blocks (i-1..i, j-1..j)
        zc = sum(zpad[a:a + nb + 1, b:b + nb + 1] for a in (0, 1) for b in (0, 1))
        nc = sum(npad[a:a + nb + 1, b:b + nb + 1] for a in (0, 1) for b in (0, 1))
        zc = zc / np.maximum(nc, 1) + self.lift
        x0 = (key[0] * C + bx * B) * self.cell
        y0 = (key[1] * C + by * B) * self.cell
        d = B * self.cell
        verts = np.stack([np.stack([x0, y0, zc[by, bx]], 1), np.stack([x0 + d, y0, zc[by, bx + 1]], 1),
                          np.stack([x0 + d, y0 + d, zc[by + 1, bx + 1]], 1),
                          np.stack([x0, y0 + d, zc[by + 1, bx]], 1)], 1).reshape(-1, 3)
        u0, v0 = bx * B / float(C), by * B / float(C)
        du = B / float(C)
        uvs = np.stack([np.stack([u0, v0], 1), np.stack([u0 + du, v0], 1),
                        np.stack([u0 + du, v0 + du], 1), np.stack([u0, v0 + du], 1)], 1).reshape(-1, 2)
        base = np.arange(len(bx)) * 4
        tris = np.concatenate([np.stack([base, base + 1, base + 2], 1), np.stack([base, base + 2, base + 3], 1)])
        # A new file name per version: RViz caches meshes by URI.
        ch.version += 1
        name = 'sssf_%d_%d_v%d' % (key[0], key[1], ch.version)
        cv2.imwrite(os.path.join(self.cache, name + '.png'), cv2.cvtColor(np.ascontiguousarray(img), cv2.COLOR_RGB2BGR))
        dae = os.path.join(self.cache, name + '.dae')
        write_textured_dae(dae, verts, uvs, tris, name + '.png')
        old = os.path.join(self.cache, 'sssf_%d_%d_v%d' % (key[0], key[1], ch.version - 3))
        for ext in ('.png', '.dae'):
            if os.path.exists(old + ext):
                os.remove(old + ext)
        m = Marker()
        m.header.frame_id = self.world
        m.ns, m.id = 'sss_mosaic', ch.marker_id
        m.type = Marker.MESH_RESOURCE
        m.mesh_resource = 'file://' + dae
        m.mesh_use_embedded_materials = True
        m.pose.orientation.w = 1.0
        m.scale.x = m.scale.y = m.scale.z = 1.0
        return m

    def update_waterfall(self, rgb, stamp):
        self.waterfall = np.roll(self.waterfall, 1, axis=0)
        self.waterfall[0] = rgb
        now = rospy.Time.now()
        if self.pub_wf.get_num_connections() and ((now - self.last_wf_pub).to_sec() > 0.25 or now < self.last_wf_pub):
            self.last_wf_pub = now
            img = Image()
            img.header.stamp = stamp
            img.header.frame_id = 'sparus2/sidescan'
            img.height, img.width = self.waterfall.shape[:2]
            img.encoding = 'rgb8'
            img.step = img.width * 3
            img.data = self.waterfall.tobytes()
            self.pub_wf.publish(img)


class FusedChunk(object):
    """Square piece of the fused grid: colour, priority (distance to the
    track of the sample kept, inf = no data) and seafloor height."""

    def __init__(self, size, marker_id):
        self.rgb = np.zeros((size, size, 3), np.float32)
        self.w = np.zeros((size, size), np.float32)   # looks averaged in the cell
        self.prio = np.full((size, size), np.inf, np.float32)
        self.z = np.zeros((size, size), np.float32)
        self.marker_id = marker_id
        self.version = 0
        self.dirty = False


if __name__ == '__main__':
    rospy.init_node('sss_projector')
    SSSProjector()
    rospy.spin()
