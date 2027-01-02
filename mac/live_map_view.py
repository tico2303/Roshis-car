"""Show the map DARO is building in RViz. Reads JSON lines from stdin."""
from array import array
import base64
import math
import zlib

from live_lidar_view import main, View
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile


class MapView(View):
    """The live view, with the position taken from the map. 'odom' is just RViz's fixed frame."""

    SHOWN = (('LIDAR', 'scan'), ('WHEELS', 'odom'), ('MAP', 'map'))

    def __init__(self, node):
        """Add the map publisher."""
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.maps = node.create_publisher(OccupancyGrid, '/map', latched)
        super().__init__(node)

    def use(self, kind, d, now):
        """Draw the map; the wheels only show that they are alive."""
        if kind == 'map':
            m = OccupancyGrid()
            m.header.frame_id, m.header.stamp = 'odom', self.stamp()
            m.info.width, m.info.height, m.info.resolution = d['width'], d['height'], d['resolution']
            m.info.origin.position.x, m.info.origin.position.y = d['x'], d['y']
            m.info.origin.orientation.z = math.sin(d['yaw'] / 2)
            m.info.origin.orientation.w = math.cos(d['yaw'] / 2)
            m.data = array('b', zlib.decompress(base64.b64decode(d['cells'])))
            self.maps.publish(m)

    def scan(self, d):
        """Move the car to where this scan was taken, then draw the scan."""
        with self.lock:
            self.motion.x, self.motion.y, self.motion.yaw = d['pose']
        self.pose()
        super().scan(d)


if __name__ == '__main__':
    main(MapView)
