"""Exercise the ROS 2 bridge with actual DDS subscribers in an isolated domain."""
import argparse
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('snapshot', type=Path)
    args = parser.parse_args()
    state = json.loads(args.snapshot.read_text(encoding='utf-8-sig'))
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ['ROS_DOMAIN_ID'] = '92'
    import rclpy
    from geometry_msgs.msg import PointStamped
    from nav_msgs.msg import Odometry, OccupancyGrid
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, Range
    from std_msgs.msg import Bool, Float32, UInt32
    from tf2_msgs.msg import TFMessage
    from rclpy.qos import DurabilityPolicy, QoSProfile

    rclpy.init(args=[])
    node = rclpy.create_node('check_4wd_topics')
    nav = state['navigation']
    topics = {'/odom': Odometry, '/map': OccupancyGrid, '/imu/data_raw': Imu,
              '/tf': TFMessage, '/tf_static': TFMessage, '/robot/scene': UInt32,
              '/clock': Clock, '/robot/target_valid': Bool, '/robot/grip': Float32}
    sonar = ['/sonar/'+side for side in ('center','left','right')]
    topics.update({key: Range for key in sonar})
    if nav['target']:
        topics['/robot/target'] = PointStamped
    received = {}
    static = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    for topic, cls in topics.items():
        qos = static if topic in ('/map','/robot/scene','/tf_static') else 10
        node.create_subscription(cls, topic, lambda msg, key=topic: received.update({key:msg}), qos)
    bridge = Path(__file__).with_name('ros2_bridge.py')
    try:
        with subprocess.Popen([sys.executable, str(bridge), '--replay', str(args.snapshot),
                               '--clock', '--once']) as child:
            end = time.monotonic() + 60
            while time.monotonic() < end and len(received) < len(topics):
                rclpy.spin_once(node, timeout_sec=.1)
                if child.poll() not in (None, 0):
                    raise RuntimeError('ROS 2 bridge exited early')
            assert child.wait(timeout=5) == 0
        assert received.keys() == topics.keys(), topics.keys() - received.keys()
        assert list(received['/map'].data) == nav['grid']
        odom = received['/odom']
        assert odom.header.frame_id == 'odom' and odom.child_frame_id == 'base_link'
        assert abs(odom.pose.pose.position.x - nav['pose'][0]) < 1e-6
        assert odom.header.stamp == received['/clock'].clock
        assert received['/imu/data_raw'].header.stamp == odom.header.stamp
        assert math.isclose(received['/imu/data_raw'].linear_acceleration.x,
                            state['tel']['imu']['accel_mg'][0]*.00981)
        assert len(received['/tf_static'].transforms) == 4
        assert received['/tf'].transforms[0].child_frame_id == 'base_link'
        assert received['/robot/target_valid'].data == bool(nav['target'])
        if nav['target']:
            assert math.isclose(received['/robot/target'].point.x, nav['target'][0])
        assert abs(received['/robot/grip'].data - state['drive']['braking']['mu']) < 1e-5
        for name, mm in zip(sonar, state['drive']['mm']):
            expected = math.inf if mm == state['drive']['none'] else mm/1000
            assert math.isclose(received[name].range, expected, abs_tol=1e-5)
        print('DDS OK', len(received), *sorted(received))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
