"""Stream the map being built on the Pi, the LiDAR and the car's position to stdout.

Sent to the Pi by live_map.sh. It only listens: closing it does not stop the mapping.
"""
import base64
import json
import math
import os
import threading
import zlib

from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, qos_profile_sensor_data, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

SCAN_FIELDS = ('angle_min', 'angle_max', 'angle_increment', 'time_increment',
               'scan_time', 'range_min', 'range_max')


def send(kind, **fields):
    """Write one JSON line; stop once the Mac has gone away."""
    try:
        print(json.dumps({'type': kind, **fields}), flush=True)
    except (BrokenPipeError, ValueError):
        os._exit(0)


def yaw(q):
    """Return the heading of a flat rotation."""
    return 2 * math.atan2(q.z, q.w)


class Sender:
    """Forward everything the Mac draws."""

    def __init__(self, node):
        """Subscribe to the mapping topics."""
        self.tf = Buffer(cache_time=Duration(seconds=10))
        self.listener = TransformListener(self.tf, node)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        node.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        node.create_subscription(Odometry, '/wheel/odom', lambda m: send('odom'), 10)

    def on_map(self, m):
        """Forward the whole map, compressed."""
        o = m.info.origin
        send('map', width=m.info.width, height=m.info.height, resolution=m.info.resolution,
             x=o.position.x, y=o.position.y, yaw=yaw(o.orientation),
             cells=base64.b64encode(zlib.compress(m.data.tobytes(), 1)).decode())

    def on_scan(self, m):
        """Forward a scan with the car's place on the map."""
        for when in (Time.from_msg(m.header.stamp), Time()):  # exact, or else the latest
            try:
                t = self.tf.lookup_transform('map', 'base_link', when).transform
                break
            except TransformException:
                continue
        else:
            return
        send('scan', pose=[t.translation.x, t.translation.y, yaw(t.rotation)],
             ranges=base64.b64encode(m.ranges.tobytes()).decode(),
             **{k: getattr(m, k) for k in SCAN_FIELDS})


rclpy.init()
main_node = rclpy.create_node('live_map_sender')
sender = Sender(main_node)
threading.Thread(target=rclpy.spin, args=(main_node,), daemon=True).start()
threading.Event().wait()
