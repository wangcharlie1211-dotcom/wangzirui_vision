#!/usr/bin/env python3
"""方向 B 的平面定位。先在起点静止启动本节点，再启动运动控制。

输入轮速里程计和 IMU。输出 map 系位姿、轨迹和 map -> exam_odom。
没有任何速度发布者。start_pose 的单位为 m、m、rad。
直接运行 python3 vision_localization.py 即启用仿真时钟。
"""
from collections import deque
from math import atan2, cos, sin, hypot, isfinite, radians, degrees
from time import monotonic

MAP, ODOM, BASE = 'map', 'exam_odom', 'exam_base_footprint'
MAX_SKEW = 0.04  # IMU 和 odom 时间戳最大允许偏差，秒


def wrap(a):
    return atan2(sin(a), cos(a))


def rotate(x, y, a):
    return cos(a)*x - sin(a)*y, sin(a)*x + cos(a)*y


def yaw_of(q):
    # 平面小车也可能有轻微颠簸，保留四元数的全部分量。
    x, y, z, w = q.x, q.y, q.z, q.w
    norm2 = x*x + y*y + z*z + w*w
    if not isfinite(norm2) or norm2 < 1e-10:
        return None
    return atan2(2*(w*z + x*y), norm2 - 2*(y*y + z*z))


def stamp_s(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def matched_yaw(samples, t):
    """相邻 IMU 姿态按最短圆弧插值，拒绝用过旧的姿态配里程计。"""
    if not samples:
        return None
    before, after = None, None
    for ts, a in samples:
        if ts <= t:
            before = (ts, a)
        if ts >= t:
            after = (ts, a)
            break
    if before and after and after[0] > before[0]:
        if max(t - before[0], after[0] - t) <= MAX_SKEW:
            f = (t - before[0]) / (after[0] - before[0])
            return wrap(before[1] + f * wrap(after[1] - before[1]))
    closest = min((p for p in (before, after) if p), key=lambda p: abs(p[0]-t))
    return closest[1] if abs(t-closest[0]) <= MAX_SKEW else None


class PlanarTracker:
    def __init__(self, start_pose=(0., 0., 0.)):
        self.x, self.y, self.a = map(float, start_pose)
        self.previous = None

    def step(self, odom, imu_yaw):
        ox, oy, oa = odom
        if self.previous is None:
            # 用起点地图朝向校准第一次 IMU 读数。
            self.bias = wrap(self.a - imu_yaw)
        else:
            px, py, pa = self.previous
            new_a = wrap(imu_yaw + self.bias)
            # 将有符号的轮速位移从里程计系转到地图系，转弯时采用中间朝向。
            wheel_mid = pa + 0.5 * wrap(oa - pa)
            map_mid = self.a + 0.5 * wrap(new_a - self.a)
            dx, dy = rotate(ox - px, oy - py, map_mid - wheel_mid)
            self.x += dx
            self.y += dy
            self.a = new_a
        self.previous = odom
        # T_map_odom = T_map_base @ inverse(T_odom_base)
        da = wrap(self.a - oa)
        rx, ry = rotate(ox, oy, da)
        return (self.x, self.y, self.a), (self.x - rx, self.y - ry, da)


def main(args=None):
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav_msgs.msg import Odometry, Path
    from sensor_msgs.msg import Imu
    from tf2_ros import TransformBroadcaster

    def set_yaw(q, a):
        q.z, q.w = sin(a/2), cos(a/2)

    class Localization(Node):
        def __init__(self):
            super().__init__('vision_localization',
                             parameter_overrides=[Parameter('use_sim_time', value=True)])
            self.start = self.declare_parameter('start_pose', [0., 0., 0.]).value
            self.tracker = PlanarTracker(self.start)
            self.imu = deque(maxlen=100)
            self.waiting = deque(maxlen=20)
            self.history = deque(maxlen=400)
            self.last_t = None
            self.last_data = self.report = monotonic()
            self.frames = 0
            self.tf_pub = TransformBroadcaster(self)
            self.pose_pub = self.create_publisher(PoseStamped, '/exam/localization/pose', 10)
            self.path_pub = self.create_publisher(Path, '/exam/localization/path', 2)
            self.create_subscription(Imu, '/exam/imu', self.on_imu, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/exam/drive_controller/odom',
                                     self.on_odom, qos_profile_sensor_data)
            self.get_logger().info('Waiting for odom + IMU at the start pose. No velocity output.')

        def on_imu(self, m):
            if m.header.frame_id != 'exam_imu' or m.orientation_covariance[0] < 0:
                return
            a = yaw_of(m.orientation)
            t = stamp_s(m.header.stamp)
            if a is None or (self.imu and t <= self.imu[-1][0]):
                return
            self.imu.append((t, a))
            self.drain()

        def on_odom(self, m):
            if m.header.frame_id != ODOM or m.child_frame_id != BASE:
                return
            t = stamp_s(m.header.stamp)
            p = m.pose.pose
            a = yaw_of(p.orientation)
            if a is None or not (isfinite(p.position.x) and isfinite(p.position.y)):
                return
            if self.last_t is not None and t < self.last_t - 0.5:
                self.get_logger().warning('Simulation time reset. Restart at the starting pose.')
                self.tracker = PlanarTracker(self.start)
                self.imu.clear()
                self.waiting.clear()
                self.history.clear()
                self.last_t = None
            self.waiting.append((t, m.header.stamp, (p.position.x, p.position.y, a)))
            self.drain()

        def drain(self):
            while self.imu and self.waiting:
                t, stamp, odom = self.waiting[0]
                if self.imu[-1][0] + 1e-7 < t:
                    return  # 等待 IMU 时间赶上当前里程计
                self.waiting.popleft()
                if self.last_t is not None and t <= self.last_t:
                    continue
                imu_yaw = matched_yaw(self.imu, t)
                if imu_yaw is None:
                    continue
                if self.last_t is not None and t - self.last_t > 0.25:
                    self.get_logger().warning('Sensor gap. Check drift before resuming motion.')
                self.last_t = t
                pose, correction = self.tracker.step(odom, imu_yaw)
                self.publish_sample(stamp, pose, correction)

        def publish_sample(self, stamp, pose, correction):
            x, y, a = pose
            tf = TransformStamped()
            tf.header.frame_id, tf.header.stamp, tf.child_frame_id = MAP, stamp, ODOM
            tf.transform.translation.x, tf.transform.translation.y = correction[:2]
            set_yaw(tf.transform.rotation, correction[2])
            self.tf_pub.sendTransform(tf)

            msg = PoseStamped()
            msg.header = tf.header
            msg.pose.position.x, msg.pose.position.y = x, y
            set_yaw(msg.pose.orientation, a)
            self.pose_pub.publish(msg)

            # 发布频率跟随里程计。静止时避免反复累积同一个轨迹点。
            if self.history:
                old = self.history[-1].pose
                moved = hypot(x - old.position.x, y - old.position.y) >= 0.01
                turned = abs(wrap(a - yaw_of(old.orientation))) >= radians(3)
            if not self.history or moved or turned:
                self.history.append(msg)
            path = Path()
            path.header = msg.header
            path.poses = list(self.history)
            if path.poses[-1] is not msg:
                path.poses.append(msg)
            self.path_pub.publish(path)

            self.frames += 1
            self.last_data = monotonic()
            dt = self.last_data - self.report
            if dt >= 1.0:
                print(f'map: x={x:+.3f} m  y={y:+.3f} m  yaw={degrees(a):+.2f} deg'
                      f'  pose={self.frames/dt:.1f} Hz (wall)', flush=True)
                self.frames = 0
                self.report = self.last_data

    rclpy.init(args=args)
    node = Localization()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.25)
            if monotonic() - node.last_data > 3:
                node.get_logger().warning('No paired measurements. Check pause, timestamps and topics.')
                node.last_data = monotonic()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
