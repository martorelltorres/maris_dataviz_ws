#!/usr/bin/env python3
"""Exploded view: republish marker layers shifted in z.

Each layer (a MarkerArray topic) is republished on ~<name> with its
markers moved from the world frame to the static frame layer_<name>,
which is the world frame shifted `z` metres vertically, so different data
products of the same area can be stacked and compared in RViz. A text
label per layer (colour ~label_color, r g b in [0, 1]) is published on
~labels, placed `label_offset` (x, y) metres from the mission_view frame.

Parameter ~layers: list of {name, topic, z, label (optional), type
(optional: markers, the default, for MarkerArray topics, or points for
PointCloud2 topics)}. Outputs are
latched, so single-message layers (e.g. the satellite mesh) reach late
subscribers.
"""

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import ColorRGBA
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray


class LayerOffset(object):
    def __init__(self):
        self.world = rospy.get_param('~world_frame', 'world')
        layers = rospy.get_param('~layers', [])
        lx, ly = [float(v) for v in rospy.get_param('~label_offset', [0.0, -40.0])]
        self.subs = []
        tfs, labels = [], MarkerArray()
        for i, layer in enumerate(layers):
            name = layer['name']
            frame = 'layer_' + name
            t = TransformStamped()
            t.header.stamp = rospy.Time.now()
            t.header.frame_id = self.world
            t.child_frame_id = frame
            t.transform.translation.z = float(layer.get('z', 0.0))
            t.transform.rotation.w = 1.0
            tfs.append(t)
            if layer.get('type', 'markers') == 'points':
                pub = rospy.Publisher('~' + name, PointCloud2, queue_size=50)
                self.subs.append(rospy.Subscriber(layer['topic'], PointCloud2, self.relay_points,
                                                  callback_args=(pub, frame), queue_size=50))
            else:
                pub = rospy.Publisher('~' + name, MarkerArray, queue_size=500, latch=True)
                self.subs.append(rospy.Subscriber(layer['topic'], MarkerArray, self.relay,
                                                  callback_args=(pub, frame), queue_size=500))
            if layer.get('label'):
                m = Marker()
                m.header.frame_id = 'mission_view'
                m.ns, m.id = 'layer_labels', i
                m.type = Marker.TEXT_VIEW_FACING
                m.pose.position.x, m.pose.position.y = lx, ly
                m.pose.position.z = float(layer.get('z', 0.0)) + float(rospy.get_param('~label_lift', 3.0))
                m.pose.orientation.w = 1.0
                m.scale.z = float(rospy.get_param('~label_size', 2.5))
                m.color = ColorRGBA(*([float(v) for v in rospy.get_param('~label_color', [1.0, 1.0, 1.0])] + [0.95]))
                m.text = layer['label']
                labels.markers.append(m)
        self.static_tfb = tf2_ros.StaticTransformBroadcaster()  # keep: owns the latched publisher
        self.static_tfb.sendTransform(tfs)
        self.pub_labels = rospy.Publisher('~labels', MarkerArray, queue_size=1, latch=True)
        self.pub_labels.publish(labels)

    def relay(self, msg, args):
        pub, frame = args
        for m in msg.markers:
            if m.header.frame_id in (self.world, '/' + self.world):
                m.header.frame_id = frame
        pub.publish(msg)

    def relay_points(self, msg, args):
        pub, frame = args
        if msg.header.frame_id in (self.world, '/' + self.world):
            msg.header.frame_id = frame
        pub.publish(msg)


if __name__ == '__main__':
    rospy.init_node('layer_offset')
    LayerOffset()
    rospy.spin()
