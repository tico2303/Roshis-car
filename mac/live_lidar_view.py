"""Show DARO's live LiDAR, body and estimated movement in RViz. Reads JSON lines from stdin."""
from array import array
import base64
from collections import deque
import json
import math
import os
import statistics
import sys
import threading
import time

from geometry_msgs.msg import Point, TransformStamped
import rclpy
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

SCAN_FIELDS = ('angle_min', 'angle_max', 'angle_increment', 'time_increment',
               'scan_time', 'range_min', 'range_max')
STALE_S = 1.5


class Motion:
    """Distance from the wheel encoders, turning from the IMU (encoders until it is ready).

    The IMU's mounting angle is unknown, so "up" and the gyro's resting offset are
    measured whenever the car has been still for about two seconds.
    """

    def __init__(self):
        """Start at the origin, facing along x."""
        self.x = self.y = self.yaw = 0.0
        self.up = self.bias = None
        self.last_odom = None
        self.last_imu_t = None
        self.imu_seen = self.wheels_moved = -1e9
        self.window = deque(maxlen=20)

    def imu_ready(self, now):
        """Report whether turning currently comes from the IMU."""
        return self.up is not None and now - self.imu_seen < 0.5

    def odom(self, d, now):
        """Add the distance driven since the previous wheel odometry message."""
        pose = (d['x'], d['y'], 2 * math.atan2(d['qz'], d['qw']))
        last, self.last_odom = self.last_odom, pose
        if last is None:
            return
        dx, dy = pose[0] - last[0], pose[1] - last[1]
        turn = math.remainder(pose[2] - last[2], 2 * math.pi)
        if math.hypot(dx, dy) > 0.5:
            return  # the odometry node restarted
        mid = last[2] + turn / 2
        dist = dx * math.cos(mid) + dy * math.sin(mid)
        if abs(dist) > 1e-4 or abs(turn) > 1e-4:
            self.wheels_moved = now
        if not self.imu_ready(now):
            self.yaw += turn
        self.x += dist * math.cos(self.yaw)
        self.y += dist * math.sin(self.yaw)

    def imu(self, d, now):
        """Add the turn since the previous IMU message."""
        gyro, acc, t = d['gyro'], d['acc'], d['t']
        dt = t - self.last_imu_t if self.last_imu_t is not None else 0.0
        self.last_imu_t, self.imu_seen = t, now
        self.window.append(gyro + acc)
        if len(self.window) == self.window.maxlen and now - self.wheels_moved > 2.5:
            columns = list(zip(*self.window))
            mean = [statistics.fmean(c) for c in columns]
            noise = [statistics.pstdev(c) for c in columns]
            size = math.hypot(*mean[3:])
            if (max(noise[:3]) < 0.01 and max(noise[3:]) < 0.2
                    and max(map(abs, mean[:3])) < 0.05 and size > 5.0):
                self.bias, self.up = mean[:3], [a / size for a in mean[3:]]
        if self.up is not None and 0 < dt < 0.5:
            self.yaw += dt * sum((g - b) * u for g, b, u in zip(gyro, self.bias, self.up))


class View:
    """Publish everything RViz draws."""

    SHOWN = (('LIDAR', 'scan'), ('WHEELS', 'odom'), ('IMU', 'imu'))

    def __init__(self, node):
        """Create publishers and the 20 Hz refresh."""
        self.node = node
        self.motion = Motion()
        self.lock = threading.Lock()
        self.times = {k: deque(maxlen=40) for _, k in self.SHOWN}
        self.scans = node.create_publisher(LaserScan, '/scan', 5)
        self.joints = node.create_publisher(JointState, '/joint_states', 5)
        self.markers = node.create_publisher(MarkerArray, '/live_status', 5)
        self.tf = TransformBroadcaster(node)
        node.create_timer(0.05, self.pose)
        node.create_timer(0.1, self.status)

    def stamp(self):
        """Return the current ROS time."""
        return self.node.get_clock().now().to_msg()

    def rate(self, kind):
        """Messages per second over the last 2 s, or 0 if that stream has gone quiet."""
        now = time.monotonic()
        recent = [t for t in list(self.times[kind]) if now - t < 2.0]
        return len(recent) / 2.0 if recent and now - recent[-1] < STALE_S else 0.0

    def handle(self, d):
        """Use one message from the car."""
        kind, now = d['type'], time.monotonic()
        if kind == 'scan':
            self.scan(d)
        else:
            self.use(kind, d, now)
        self.times[kind].append(now)

    def scan(self, d):
        """Draw a LiDAR scan."""
        msg = LaserScan(**{k: d[k] for k in SCAN_FIELDS})
        msg.ranges = array('f', base64.b64decode(d['ranges']))
        msg.header.frame_id, msg.header.stamp = 'laser', self.stamp()
        self.scans.publish(msg)

    def use(self, kind, d, now):
        """Update the estimated movement."""
        with self.lock:
            getattr(self.motion, {'odom': 'odom', 'imu': 'imu'}[kind])(d, now)

    def pose(self):
        """Publish where the car is estimated to be."""
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id, t.header.stamp = 'odom', 'base_link', self.stamp()
        with self.lock:
            m = self.motion
            t.transform.translation.x, t.transform.translation.y = m.x, m.y
            t.transform.rotation.z = math.sin(m.yaw / 2)
            t.transform.rotation.w = math.cos(m.yaw / 2)
        self.tf.sendTransform(t)

    def status(self):
        """Publish the front arrow and labels, and clear old scans."""
        stamp = self.stamp()
        rates = {name: self.rate(kind) for name, kind in self.SHOWN}
        if not rates['LIDAR']:  # old data must never look live
            empty = LaserScan()
            empty.header.frame_id, empty.header.stamp = 'laser', stamp
            self.scans.publish(empty)
        with self.lock:
            ready, x, y = self.motion.up is not None, self.motion.x, self.motion.y
        lines = []
        for name, rate in rates.items():
            wait = name == 'IMU' and not ready
            text = f'LIVE {rate:.0f}/s' if rate else 'NO DATA'
            lines.append((name, 'KEEP THE CAR STILL' if rate and wait else text,
                          rate and not wait))
        markers = [self.label(i, f'{name}: {text}', x - 0.5 - 0.17 * i, y, ok)
                   for i, (name, text, ok) in enumerate(lines)]
        arrow = Marker(type=Marker.ARROW, action=Marker.ADD, id=10)
        arrow.header.frame_id = 'base_link'
        arrow.pose.orientation.w = 1.0
        arrow.points = [Point(x=0.0, z=0.12), Point(x=0.32, z=0.12)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.035, 0.1, 0.1
        arrow.color.r, arrow.color.g, arrow.color.a = 1.0, 0.85, 1.0
        self.markers.publish(MarkerArray(markers=markers + [arrow]))
        wheels = JointState(name=['left_wheel_joint', 'right_wheel_joint'], position=[0.0, 0.0])
        wheels.header.stamp = stamp
        self.joints.publish(wheels)

    @staticmethod
    def label(number, text, x, y, ok):
        """Build one status line below the car on screen, green when fine and orange when not."""
        m = Marker(type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, id=number, text=text)
        m.header.frame_id = 'odom'  # so the lines stay level when the car turns
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, 0.3
        m.pose.orientation.w = 1.0
        m.scale.z = 0.13
        m.color.a, m.color.r, m.color.g = 1.0, 0.2 if ok else 1.0, 1.0 if ok else 0.55
        return m


def main(view_class=View):
    """Read the stream until it ends."""
    rclpy.init()
    node = rclpy.create_node('live_lidar_view')
    view = view_class(node)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    for line in sys.stdin:
        try:
            view.handle(json.loads(line))
        except (ValueError, KeyError, TypeError):
            continue
    time.sleep(STALE_S + 1.0)  # let the view show NO DATA before leaving
    os._exit(0)  # skip ROS teardown while the background thread still spins


if __name__ == '__main__':
    main()
