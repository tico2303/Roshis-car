"""Run DARO's LiDAR and stream it, with the car's odometry and IMU, to stdout.

Sent to the Pi by live_lidar.sh. It only listens to the car's own nodes.
"""
import base64
import json
import os
import signal
import subprocess
import sys
import threading
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan

PARAMS = os.path.expanduser(
    '~/Code/Roshis-car/pi/daro_ros2_ws/src/daro_slam/config/lidar.yaml')
DRIVER = os.path.expanduser(
    '~/Code/ros2_drivers_ws/install/sllidar_ros2/lib/sllidar_ros2/sllidar_node')
# The LiDAR driver gets its own ROS domain; the car's service uses domain 0.
LIDAR_ENV = {'ROS_DOMAIN_ID': '98', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}
CAR_ENV = {'ROS_DOMAIN_ID': '0', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}

done = threading.Event()
lock = threading.Lock()


def send(kind, **fields):
    """Write one JSON line; once the Mac has gone away, ask the program to finish."""
    try:
        with lock:
            print(json.dumps({'type': kind, **fields}), flush=True)
    except (BrokenPipeError, ValueError):
        done.set()


def on_scan(m):
    """Forward a LiDAR scan."""
    send('scan', angle_min=m.angle_min, angle_max=m.angle_max,
         angle_increment=m.angle_increment, time_increment=m.time_increment,
         scan_time=m.scan_time, range_min=m.range_min, range_max=m.range_max,
         ranges=base64.b64encode(m.ranges.tobytes()).decode())


def on_odom(m):
    """Forward the wheel odometry pose."""
    p, q = m.pose.pose.position, m.pose.pose.orientation
    send('odom', x=p.x, y=p.y, qz=q.z, qw=q.w)


def on_imu(m):
    """Forward the raw gyro and accelerometer."""
    g, a = m.angular_velocity, m.linear_acceleration
    send('imu', t=m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
         gyro=[g.x, g.y, g.z], acc=[a.x, a.y, a.z])


def listen(env, topics):
    """Subscribe to topics in one ROS domain and handle them in the background."""
    os.environ.update(env)
    context = rclpy.Context()
    rclpy.init(context=context,
               signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = rclpy.create_node('live_view_sender', context=context)
    for msg_type, topic, callback in topics:
        node.create_subscription(msg_type, topic, callback, qos_profile_sensor_data)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    return node


def lidar_busy():
    """Report whether a LiDAR driver is running; wait a little for one that is just stopping."""
    for _ in range(16):
        if subprocess.run(['pgrep', '-x', 'sllidar_node'],
                          stdout=subprocess.DEVNULL).returncode != 0:
            return False
        time.sleep(0.5)
    return True


def main():
    """Start the driver, forward data, and always stop the driver again."""
    if lidar_busy():
        sys.exit('The LiDAR is already in use on the Pi (mapping or another viewer).')
    for s in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT):
        signal.signal(s, lambda *_: done.set())
    os.environ['RMW_IMPLEMENTATION'] = 'rmw_fastrtps_cpp'
    os.environ.pop('ROS_STATIC_PEERS', None)
    driver = subprocess.Popen(
        [DRIVER, '--ros-args', '-r', '__node:=sllidar', '--params-file', PARAMS],
        stdout=sys.stderr, start_new_session=True, env={**os.environ, **LIDAR_ENV})
    try:
        listen(LIDAR_ENV, [(LaserScan, '/scan', on_scan)])
        car = listen(CAR_ENV, [(Odometry, '/wheel/odom', on_odom),
                               (Imu, '/imu/data_raw', on_imu)])
        done.wait(4)
        found = [t for t in ('/wheel/odom', '/imu/data_raw') if car.count_publishers(t)]
        print(f'Car topics found: {found}', file=sys.stderr)
        while not done.wait(0.5):
            if driver.poll() is not None:
                print('The LiDAR driver stopped.', file=sys.stderr)
                break
    finally:
        driver.send_signal(signal.SIGINT)
        try:
            driver.wait(5)
        except subprocess.TimeoutExpired:
            driver.kill()
        sys.stderr.flush()
        os._exit(0)  # skip ROS teardown while background threads still spin


main()
