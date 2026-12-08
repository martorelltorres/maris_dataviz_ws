#!/usr/bin/env python3
"""Panel with the data of the replayed mission, as an image for RViz.

Renders, from the outputs of the other nodes, the figures that grow as the
mission is replayed and publishes them as an image (~image, latched), to
show in an RViz Image display:

- mission time, distance travelled, current depth and altitude (nav/trail,
  nav/altitude);
- seafloor mapped by the multibeam (area of the bathymetry tiles,
  multibeam/bathymetry) and raw soundings received (multibeam);
- camera images in the mosaic and area they cover (camera/mosaic);
- side-scan pings received (sss/port) and area covered by the side-scan
  mosaic (sss/mosaic).

Areas of overlapping products (images, side-scan strips) are the union of
their footprints on a ~coverage_cell grid. Figures without data are not
shown, so the panel fits the sensors of the mission.

Parameters: ~width / ~height (px), ~rate (Hz),
~coverage_cell (m).
"""

import re
import struct

import cv2
import numpy as np
import rospy
from PIL import Image as PILImage, ImageDraw, ImageFont
from nav_msgs.msg import Path
from sensor_msgs.msg import Image, Range
from visualization_msgs.msg import Marker, MarkerArray

FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
FONT_BOLD = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
RE_POS = re.compile(r'<float_array id="pos-a"[^>]*>([^<]*)</float_array>')
RE_P = re.compile(r'<p>([^<]*)</p>')


def tri_area(points):
    """Sum of the horizontal areas of a TRIANGLE_LIST."""
    if len(points) < 3:
        return 0.0
    p = np.array([(q.x, q.y) for q in points[:len(points) // 3 * 3]]).reshape(-1, 3, 2)
    a, b, c = p[:, 0], p[:, 1], p[:, 2]
    return float(np.abs((b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1])
                        - (c[:, 0] - a[:, 0]) * (b[:, 1] - a[:, 1])).sum() / 2.0)


def dae_triangles(path):
    """(M, 3, 2) horizontal triangles of a mesh written by write_textured_dae."""
    text = open(path).read()
    pos = np.array(RE_POS.search(text).group(1).split(), dtype=float).reshape(-1, 3)
    idx = np.array(RE_P.search(text).group(1).split(), dtype=int).reshape(-1, 3, 3)[:, :, 0]
    return pos[idx][:, :, :2]


def text_width(font, text):
    """Width in px of text (Pillow >= 8 and older versions)."""
    if hasattr(font, 'getbbox'):
        return font.getbbox(text)[2]
    return font.getsize(text)[0]


class Coverage(object):
    """Union of footprints on a grid of `cell` metres."""

    def __init__(self, cell):
        self.cell = cell
        self.cells = set()

    def add(self, tris):
        if not len(tris):
            return
        g = tris / self.cell
        lo = np.floor(g.reshape(-1, 2).min(0)).astype(int) - 1
        hi = np.ceil(g.reshape(-1, 2).max(0)).astype(int) + 1
        if np.prod(hi - lo) > 4e7:  # implausible footprint
            return
        mask = np.zeros((hi[1] - lo[1], hi[0] - lo[0]), np.uint8)
        pts = np.round((g - lo) * 4).astype(np.int32)  # 2 bits of sub-cell precision
        cv2.fillPoly(mask, list(pts), 1, lineType=cv2.LINE_8, shift=2)
        yy, xx = np.nonzero(mask)
        self.cells.update(((xx + lo[0]).astype(np.int64) << 32 | (yy + lo[1]).astype(np.int64) & 0xffffffff).tolist())

    def area(self):
        return len(self.cells) * self.cell ** 2


def pc2_points(raw):
    """height * width of a serialized sensor_msgs/PointCloud2."""
    n = struct.unpack_from('<I', raw, 12)[0]  # header: seq, stamp (2), frame_id length
    h, w = struct.unpack_from('<II', raw, 16 + n)
    return h * w


class StatsPanel(object):
    def __init__(self):
        self.w = int(rospy.get_param('~width', 640))
        self.h = int(rospy.get_param('~height', 470))
        cell = float(rospy.get_param('~coverage_cell', 0.25))
        self.t0 = self.t_last = None
        self.dist, self.last_xyz, self.depth, self.alt = 0.0, None, None, None
        self.mb_tiles, self.soundings = {}, 0
        self.images, self.img_cov = set(), Coverage(cell)
        self.pings, self.sss_tiles, self.sss_cov = 0, set(), Coverage(cell)
        self.dirty = True
        self.pub = rospy.Publisher('~image', Image, queue_size=1, latch=True)
        rospy.Subscriber('nav/trail', Path, self.on_trail, queue_size=5)
        rospy.Subscriber('nav/altitude', Range, self.on_alt, queue_size=50)
        rospy.Subscriber('multibeam/bathymetry', MarkerArray, self.on_mb, queue_size=20)
        rospy.Subscriber('camera/mosaic', MarkerArray, self.on_images, queue_size=100)
        rospy.Subscriber('sss/mosaic', MarkerArray, self.on_sss, queue_size=100)
        rospy.Subscriber('multibeam', rospy.AnyMsg, self.on_soundings, queue_size=1000)
        rospy.Subscriber('sss_pings', rospy.AnyMsg, self.on_ping, queue_size=1000)
        self.render()
        rospy.Timer(rospy.Duration(1.0 / float(rospy.get_param('~rate', 2.0))), self.tick)

    # ------------------------------------------------------------- inputs
    def on_trail(self, msg):
        for ps in msg.poses[-50:]:
            p = ps.pose.position
            stamp = ps.header.stamp.to_sec() or msg.header.stamp.to_sec()
            if self.t_last is not None and stamp <= self.t_last:
                continue
            if self.t0 is None:
                self.t0 = stamp
            self.t_last = stamp
            if self.last_xyz is not None:
                self.dist += float(np.linalg.norm(np.subtract((p.x, p.y, p.z), self.last_xyz)))
            self.last_xyz = (p.x, p.y, p.z)
            self.depth = -p.z
        self.dirty = True

    def on_alt(self, msg):
        self.alt = msg.range

    def on_mb(self, msg):
        for m in msg.markers:
            if m.type == Marker.TRIANGLE_LIST:
                self.mb_tiles[(m.ns, m.id)] = tri_area(m.points)
        self.dirty = True

    def mesh_tiles(self, msg, seen, cov):
        for m in msg.markers:
            path = m.mesh_resource.replace('file://', '')
            if m.type != Marker.MESH_RESOURCE or not path or path in seen:
                continue
            seen.add(path)
            try:
                cov.add(dae_triangles(path))
            except (IOError, AttributeError, ValueError):
                pass
        self.dirty = True

    def on_images(self, msg):
        self.mesh_tiles(msg, self.images, self.img_cov)

    def on_sss(self, msg):
        self.mesh_tiles(msg, self.sss_tiles, self.sss_cov)

    def on_soundings(self, msg):
        try:
            self.soundings += pc2_points(msg._buff)
        except struct.error:
            pass

    def on_ping(self, msg):
        self.pings += 1

    # ------------------------------------------------------------- output
    def rows(self):
        """(label, value with unit) of the figures that have data."""
        out = []
        if self.t0 is not None and self.t_last > self.t0:
            sec = int(self.t_last - self.t0)
            out.append(('Mission time', '%d min %02d s' % (sec // 60, sec % 60)))
        if self.dist > 0:
            out.append(('Distance travelled', '%.0f m' % self.dist))
        if self.depth is not None:
            out.append(('Depth', '%.1f m' % self.depth))
        if self.alt:
            out.append(('Altitude above seafloor', '%.1f m' % self.alt))
        mb = sum(self.mb_tiles.values())
        if mb > 0:
            out.append(('Seafloor mapped (multibeam)', '%.0f m²' % mb))
        if self.soundings:
            out.append(('Multibeam soundings', '%.1f M points' % (self.soundings / 1e6) if self.soundings >= 1e5
                        else '%d points' % self.soundings))
        if self.images:
            out.append(('Camera images', '%d images' % len(self.images)))
            out.append(('Area photographed', '%.0f m²' % self.img_cov.area()))
        if self.pings:
            out.append(('Side-scan pings', '%d pings' % self.pings))
        if self.sss_tiles:
            out.append(('Area covered by side-scan', '%.0f m²' % self.sss_cov.area()))
        return out

    def font(self, bold, size):
        try:
            return ImageFont.truetype(FONT_BOLD if bold else FONT, size)
        except IOError:
            return ImageFont.load_default()

    def render(self):
        img = PILImage.new('RGB', (self.w, self.h), (8, 22, 38))  # RViz background
        d = ImageDraw.Draw(img)
        k = min(self.w / 640.0, self.h / 470.0)
        title, label, value = self.font(True, int(34 * k)), self.font(False, int(21 * k)), self.font(True, int(27 * k))
        m = int(24 * k)
        d.text((m, int(18 * k)), 'Mission data', font=title, fill=(255, 255, 255))
        d.line((m, int(66 * k), self.w - m, int(66 * k)), fill=(90, 120, 150), width=1)
        rows = self.rows()
        step = min(int(48 * k), (self.h - int(84 * k)) // max(len(rows), 1))
        for i, (lab, val) in enumerate(rows):
            y = int(80 * k) + i * step
            d.text((m, y + int(4 * k)), lab, font=label, fill=(190, 205, 220))
            d.text((self.w - m - text_width(value, val), y), val, font=value, fill=(255, 230, 120))
        msg = Image()
        msg.header.stamp = rospy.Time.now()
        msg.height, msg.width, msg.encoding, msg.step = self.h, self.w, 'rgb8', self.w * 3
        msg.data = img.tobytes()
        self.pub.publish(msg)
        self.dirty = False

    def tick(self, _):
        if self.dirty or self.soundings or self.pings:
            self.render()


def main():
    rospy.init_node('stats')
    StatsPanel()
    rospy.spin()


if __name__ == '__main__':
    main()
