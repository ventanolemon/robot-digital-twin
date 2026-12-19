"""Read-only ROS 2 publisher for the 4WD driving stands. See tools/ROS2.md."""
import argparse
from http.client import HTTPConnection, HTTPException
import json
import math
from pathlib import Path
import sys
import time
from urllib.parse import urlsplit


# Acoustic windows in twin/sonars.py, with transducers 9 mm proud of the face.
# Keep this file standalone so it can run in ROS without importing MuJoCo.
WINDOWS = (('center', .162, 0., 0), ('left', .1739218, .08111334, 8),
           ('right', .1739218, -.08111334, -8))
IMU_POS = (-.008, -.015, .1365)  # mpu6050, model/geometry.json
NS = 1_000_000_000


def snapshot(url):
    # Never follow redirects or forward user-provided request paths.
    conn = HTTPConnection(url.hostname, url.port, timeout=1.5)
    try:
        conn.request('GET', '/snapshot')
        response = conn.getresponse()
        if response.status != 200:
            raise ValueError(f'/snapshot HTTP {response.status}')
        return json.loads(response.read())
    finally:
        conn.close()


def finite(v):
    return type(v) in (int, float) and math.isfinite(v)


def vector(values, length):
    if isinstance(values, list) and len(values) == length and all(map(finite, values)):
        return tuple(map(float, values))


def sonar_metres(mm, no_echo):
    if not finite(mm) or mm <= 0:
        return math.nan
    if mm == no_echo or mm > 20000/58*10:
        return math.inf
    return mm/1000 if mm >= 20 else -math.inf


def rotation(q, yaw):
    q.z, q.w = math.sin(yaw/2), math.cos(yaw/2)


def broadcast(node, args):
    """Create publishers after ROS init. All messages for one sample share a stamp."""
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import PointStamped, TransformStamped
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, Range
    from std_msgs.msg import Bool, Float32, UInt32
    from tf2_msgs.msg import TFMessage

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    odom = node.create_publisher(Odometry, '/odom', 5)
    imu = node.create_publisher(Imu, '/imu/data_raw', 5)
    ranges = [node.create_publisher(Range, '/sonar/'+name, 5) for name, *_ in WINDOWS]
    grid = node.create_publisher(OccupancyGrid, '/map', latched)
    target = node.create_publisher(PointStamped, '/robot/target', 1)
    valid = node.create_publisher(Bool, '/robot/target_valid', 1)
    grip = node.create_publisher(Float32, '/robot/grip', 1)
    scene = node.create_publisher(UInt32, '/robot/scene', latched)
    clock = node.create_publisher(Clock, '/clock', 1) if args.clock else None
    static_tf = node.create_publisher(TFMessage, '/tf_static', latched)
    dynamic_tf = node.create_publisher(TFMessage, '/tf', 100)

    def transform(stamp, parent, child, xyz, yaw=0.):
        tr = TransformStamped()
        tr.header.stamp, tr.header.frame_id, tr.child_frame_id = stamp, parent, child
        p = tr.transform.translation
        p.x, p.y, p.z = xyz
        rotation(tr.transform.rotation, yaw)
        return tr

    def fixed_frames(stamp):
        frames = [transform(stamp, 'base_link', 'imu_link', IMU_POS)]
        for name, x, y, angle in WINDOWS:
            a = math.radians(angle)
            xyz = (x+.009*math.cos(a), y+.009*math.sin(a), .044)
            frames.append(transform(stamp, 'base_link', 'sonar_'+name, xyz, a))
        static_tf.publish(TFMessage(transforms=frames))

    def sensors(stamp, raw, drive):
        accel = vector(raw.get('accel_mg'), 3)
        gyro = vector(raw.get('gyro_dps'), 3)
        if accel or gyro:
            msg = Imu()
            msg.header.stamp, msg.header.frame_id = stamp, 'imu_link'
            msg.orientation_covariance[0] = -1.  # orientation is not observed
            if accel:
                v = msg.linear_acceleration
                v.x, v.y, v.z = (a * .00981 for a in accel)
            else:
                msg.linear_acceleration_covariance[0] = -1.
            if gyro:
                v = msg.angular_velocity
                v.x, v.y, v.z = map(math.radians, gyro)
            else:
                msg.angular_velocity_covariance[0] = -1.
            imu.publish(msg)
        readings = drive.get('mm')
        if isinstance(readings, list):
            for (name, *_), pub, mm in zip(WINDOWS, ranges, readings):
                msg = Range()
                msg.header.stamp, msg.header.frame_id = stamp, 'sonar_'+name
                msg.radiation_type, msg.field_of_view = Range.ULTRASOUND, math.radians(16)
                msg.min_range, msg.max_range = .020, 20000/58/100
                msg.range = sonar_metres(mm, drive.get('none', 9990))
                pub.publish(msg)
        return math.radians(gyro[2]) if gyro else None

    def occupancy(stamp, started, nav):
        origin = vector(nav.get('origin'), 2)
        w, h = nav.get('width'), nav.get('height')
        res, data = nav.get('resolution'), nav.get('grid')
        if not (origin and type(w) is int and type(h) is int and w > 0 and h > 0
                and finite(res) and res > 0 and isinstance(data, list) and len(data) == w*h
                and all(type(v) is int and -1 <= v <= 100 for v in data)):
            return
        msg = OccupancyGrid()
        msg.header.stamp, msg.header.frame_id = stamp, 'odom'
        msg.info.map_load_time, msg.info.resolution = started, float(res)
        msg.info.width, msg.info.height = w, h
        msg.info.origin.position.x, msg.info.origin.position.y = origin
        msg.info.origin.orientation.w = 1.
        msg.data = data  # row-major from lower left, no screen-space flip
        grid.publish(msg)

    last_scene = last_t = started = None
    previous_ns = offset = 0

    def publish(s):
        nonlocal last_scene, last_t, started, previous_ns, offset
        sid, t = s.get('scene'), s.get('t')
        if s.get('stand') not in ('empty', 'blocks', 'terrain'):
            raise ValueError('Выберите один из трёх стендов вождения.')
        if type(sid) is not int or sid < 0 or not finite(t) or t < 0:
            raise ValueError('Нет номера сцены или времени симуляции.')
        if not args.replay and (sid, t) == (last_scene, last_t):
            return False
        reset = sid != last_scene or t < last_t
        if args.clock:
            now = round(t*NS)
            if reset and last_t is not None:
                offset = previous_ns+1-now  # keep /clock monotonic across resets
            ns = previous_ns + round(NS/args.rate) if args.replay and not reset else now + offset
        else:
            ns = time.time_ns()
        previous_ns = max(previous_ns+1, ns)  # zero is uninitialised ROS time
        sec, nsec = divmod(previous_ns, NS)
        stamp = Time(sec=sec, nanosec=nsec)
        if clock:
            clock.publish(Clock(clock=stamp))
        if last_t is None:
            fixed_frames(stamp)
        if reset:
            started = stamp
            scene.publish(UInt32(data=sid))
        last_scene, last_t = sid, t
        drive, nav = s.get('drive') or {}, s.get('navigation') or {}
        brake = drive.get('braking') or {}
        yaw_rate = sensors(stamp, (s.get('tel') or {}).get('imu') or {}, drive)
        mu = brake.get('mu')
        if finite(mu):
            grip.publish(Float32(data=float(mu)))
        pose = vector(nav.get('pose'), 3)
        if pose:
            x, y, yaw = pose
            msg = Odometry()
            msg.header.stamp, msg.header.frame_id, msg.child_frame_id = stamp, 'odom', 'base_link'
            msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
            rotation(msg.pose.pose.orientation, yaw)
            speed = brake.get('velocity_m_s')
            if finite(speed):
                msg.twist.twist.linear.x = float(speed)
            else:
                msg.twist.covariance[0] = 1.e6
            if yaw_rate is not None:
                msg.twist.twist.angular.z = yaw_rate
            else:
                msg.twist.covariance[35] = 1.e6
            frame = transform(stamp, 'odom', 'base_link', (x, y, 0.), yaw)
            dynamic_tf.publish(TFMessage(transforms=[frame]))
            odom.publish(msg)
        occupancy(stamp, started, nav)
        xy = vector(nav.get('target'), 2)
        valid.publish(Bool(data=xy is not None))
        if xy:
            msg = PointStamped()
            msg.header.stamp, msg.header.frame_id = stamp, 'odom'
            msg.point.x, msg.point.y = xy
            target.publish(msg)
        return True

    return publish


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--url', default='http://127.0.0.1:8779', help='Адрес сервера симулятора')
    source.add_argument('--replay', type=Path, help='Публиковать один JSON-снимок без сети')
    source.add_argument('--stdin', action='store_true', help='Читать снимки NDJSON в UTF-8 до конца потока')
    parser.add_argument('--rate', type=float, default=20., help='Частота запросов или повтора в Гц')
    parser.add_argument('--once', action='store_true', help='Опубликовать один кадр и завершить работу')
    parser.add_argument('--clock', action='store_true', help='Публиковать модельное время в /clock')
    pos = sys.argv.index('--ros-args') if '--ros-args' in sys.argv else len(sys.argv)
    args = parser.parse_args(sys.argv[1:pos])
    if not 0 < args.rate <= 200:
        parser.error('Частота должна быть положительной и не превышать 200 Гц.')
    url = urlsplit(args.url)
    if url.scheme != 'http' or not url.hostname or url.path not in ('', '/', '/snapshot'):
        parser.error('Укажите адрес HTTP-сервера или его /snapshot.')
    try:
        replay = json.loads(args.replay.read_text(encoding='utf-8-sig')) if args.replay else None
    except (OSError, ValueError) as exc:
        parser.error(str(exc))
    try:
        import rclpy
        from rclpy.executors import ExternalShutdownException
    except ImportError:
        parser.error('Нужно окружение ROS 2 с rclpy. См. tools/ROS2.md.')
    rclpy.init(args=[sys.argv[0], *sys.argv[pos:]])
    node = rclpy.create_node('robot_4wd_bridge', start_parameter_services=False)
    try:
        publish = broadcast(node, args)
        if args.once:
            time.sleep(1.)  # allow participants to discover the volatile publishers
        warn_at = 0.
        while rclpy.ok():
            deadline = time.monotonic() + 1/args.rate
            try:
                if args.stdin:
                    line = sys.stdin.buffer.readline()
                    if not line:
                        time.sleep(.3)  # let DDS deliver the last sample before shutdown
                        break
                    if not line.strip():
                        continue
                    frame = json.loads(line.decode('utf-8-sig'))
                else:
                    frame = replay if args.replay else snapshot(url)
                if not isinstance(frame, dict):
                    raise ValueError('Ожидается объект JSON со снимком симулятора.')
                publish(frame)
            except (OSError, HTTPException, ValueError) as exc:
                if args.once or args.replay:
                    parser.error(str(exc))
                if time.monotonic() >= warn_at:
                    node.get_logger().warning(str(exc))
                    warn_at = time.monotonic()+5.
            if args.once:
                time.sleep(.3)
                break
            # The polling schedule must not depend on the /clock we produce.
            rclpy.spin_once(node, timeout_sec=0.)
            if not args.stdin:  # the upstream NDJSON producer sets the rate
                time.sleep(max(0., deadline - time.monotonic()))
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
