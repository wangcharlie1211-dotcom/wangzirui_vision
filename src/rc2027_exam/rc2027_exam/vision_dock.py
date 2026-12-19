#!/usr/bin/env python3
"""RC2027 方向 B，开阔平地、直立静止方块的仿真控制练习。

默认只预览停靠目标，完全不创建速度发布器。直接运行时加 --drive 实际控车。
先在起点启动 cube_check.py 和 vision_localization.py，运动过程中不要重启定位。
本文件只使用学生节点和题目提供的传感器话题。位置 m，角度 rad，时间 s。
"""
from collections import deque
from math import atan2, cos, sin, hypot, isfinite, degrees, radians, pi
from statistics import median
from time import monotonic
import json

CMD = '/exam/drive_controller/cmd_vel_unstamped'
HALF = 0.61 / 2 + 0.20 / 2  # 车中心到车头 + 方块中心到表面
ZERO = (0.0, 0.0)
MAX_V, MAX_W = 0.18, 0.60
POS_TOL, ANG_TOL = 0.010, radians(2.0)
FRESH = 0.65


def wrap(a):
    return atan2(sin(a), cos(a))


def clip(x, limit):
    return max(-limit, min(x, limit))


def angle_from(q):
    norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    if not isfinite(norm) or norm < 1e-9:
        return float('nan')
    return atan2(2*(q.w*q.z + q.x*q.y), norm - 2*(q.y*q.y + q.z*q.z))


def face_angle(yaw, reference):
    """正方形有四个等价方向，选最接近参考方向的朝内法向。"""
    return wrap(reference + (yaw - reference + pi/4) % (pi/2) - pi/4)


def to_map(car, observed, reference=None):
    x, y, a = car
    u, v, z, b = observed
    cx = x + u*cos(a) - v*sin(a)
    cy = y + u*sin(a) + v*cos(a)
    # 从起点看向方块的一面。锁定后不因另一个面进入视野而换面。
    ref = atan2(cy, cx) if reference is None else reference
    return cx, cy, z, face_angle(a+b, ref)


def goal_for(cube, offset=(0.20, 0.0)):
    """沿外法线后退，再沿其左侧平移。符号与发题包的 second_goal 一致。"""
    x, y, _, a = cube
    d, side = HALF + offset[0], offset[1]
    return x - d*cos(a) + side*sin(a), y - d*sin(a) - side*cos(a), a


def average_cube(obs):
    a0 = obs[0][3]
    return (median(p[0] for p in obs), median(p[1] for p in obs),
            median(p[2] for p in obs), wrap(a0 + median(wrap(p[3]-a0) for p in obs)))


def stable(obs):
    if len(obs) < 5:
        return False
    x, y, _, a = average_cube(obs)
    return all(hypot(p[0]-x, p[1]-y) < 0.025 and
               abs(wrap(p[3]-a)) < radians(3) for p in obs)


def stream_fault(now, wall, received):
    """同时看仿真时间和墙钟时间，防止暂停或旧数据积压时沿用速度。"""
    for name in ('pose', 'odom', 'vision'):
        if name not in received:
            return 'waiting for ' + name
        stamp, arrival = received[name]
        if now - stamp > FRESH or wall - arrival > FRESH or stamp > now + 0.3:
            return 'stale ' + name
    return ''


class Dock:
    """先转向目标位置、接近、对正，再用停稳后的新图像复核。"""
    def __init__(self, drive=False):
        self.drive = drive
        self.vmax, self.wmax = MAX_V, MAX_W
        self.turn_kp, self.approach_kp = 2.4, 1.25
        self.steering_kp, self.align_kp = 2.8, 2.4
        self.state = 'WAIT'
        self.error = ''
        self.offset = (0.20, 0.)
        self.cube = self.goal = None
        self.samples = deque(maxlen=5)
        self.last_image = -1.
        self.visible_since = None
        self.start = self.settled = self.step_time = None
        self.retries = 0
        self.last_check = None

    def stop(self, reason):
        self.state, self.error = 'STOP', reason
        return ZERO

    def change(self, state, now):
        self.state, self.step_time = state, now
        self.samples.clear()
        self.settled = None
        return ZERO

    def set_offset(self, x, y):
        if self.state == 'STOP':
            return
        if not (isfinite(x) and isfinite(y) and x > 0):
            self.stop('invalid target_offset')
            return
        if (x, y) != self.offset:
            self.offset = (x, y)
            if self.state != 'STOP':
                self.state = 'WAIT'
                self.cube = self.goal = self.start = None
                self.samples.clear()
                self.retries = 0
                self.visible_since = None
                self.last_check = None

    def observe(self, stamp, cube):
        if stamp <= self.last_image or not all(map(isfinite, cube)):
            return
        if stamp - self.last_image > 0.45:
            self.samples.clear()
        self.last_image = stamp
        if self.state in ('WAIT', 'PREVIEW') or (
                self.state == 'VERIFY' and self.settled is not None and stamp > self.settled+0.25):
            self.samples.append(cube)

    def step(self, now, car, speed, fault=''):
        if self.state in ('STOP', 'ARRIVED'):
            return ZERO
        if fault:
            if self.state in ('WAIT', 'PREVIEW'):
                self.samples.clear()
                self.goal = self.cube = None
                self.state = 'WAIT'
                return ZERO
            return self.stop(fault)
        x, y, a = car
        if not all(map(isfinite, (*car, *speed))):
            return self.stop('nonfinite sensor value')
        still = abs(speed[0]) < 0.012 and abs(speed[1]) < 0.035
        if self.state in ('WAIT', 'PREVIEW'):
            if not still or now-self.last_image > 0.35:
                self.samples.clear()
                self.state, self.goal, self.cube = 'WAIT', None, None
                return ZERO
            if not stable(self.samples):
                return ZERO
            self.cube = average_cube(self.samples)
            self.goal = goal_for(self.cube, self.offset)
            if not self.drive:
                self.state = 'PREVIEW'
                return ZERO
            self.start = now
            return self.change('TURN', now)

        if now - self.start > 70 or now < self.start:
            return self.stop('time limit or clock reset')
        if hypot(self.cube[0]-x, self.cube[1]-y) < 0.55:
            return self.stop('too close for safe rotation')
        # 急转时目标会暂时离开镜头。图像流仍须更新；若目标预计完整可见却持续
        # 没有姿态，则锁零，不能使用旧目标一直走到终点。
        vx, vy = self.cube[0] - x, self.cube[1] - y
        forward = vx*cos(a) + vy*sin(a) - 0.18
        lateral = -vx*sin(a) + vy*cos(a)
        expected = forward > 0.29 and abs(lateral) + 0.20 < 0.86*forward
        if expected and now - self.last_image > 0.65:
            if self.visible_since is None:
                self.visible_since = now
            if now - self.visible_since > 0.35:
                return self.stop('cube missing in expected field of view')
            return ZERO
        self.visible_since = None
        gx, gy, final_yaw = self.goal
        dx, dy = gx-x, gy-y
        distance = hypot(dx, dy)
        bearing = wrap(atan2(dy, dx) - a)
        heading = wrap(final_yaw - a)
        # P 控制：角度差取最短方向，转向时不前进，线速度随剩余距离减小。
        if self.state in ('TURN', 'MOVE'):
            if distance <= POS_TOL * 0.65:
                return self.change('ALIGN', now)
            if self.state == 'TURN':
                if abs(bearing) > radians(2):
                    return 0., clip(self.turn_kp * bearing, self.wmax)
                return self.change('MOVE', now)
            if abs(bearing) > radians(35):
                return self.change('TURN', now)
            return min(self.vmax, self.approach_kp*distance)*cos(bearing), clip(self.steering_kp*bearing, self.wmax)

        if self.state == 'ALIGN':
            if abs(heading) > radians(0.7):
                return 0., clip(self.align_kp * heading, self.wmax)
            return self.change('VERIFY', now)

        # 必须使用停车之后拍到的 5 个不同时间戳，不能用出发时的图像确认到达。
        if now - self.step_time > 6.:
            return self.stop('no stable visual confirmation after stop')
        if not still:
            self.samples.clear()
            self.settled = None
            return ZERO
        if self.settled is None:
            self.settled = now
        if not stable(self.samples) or now - self.last_image > 0.35:
            return ZERO
        seen = average_cube(self.samples)
        if (hypot(seen[0]-self.cube[0], seen[1]-self.cube[1]) > 0.12 or
                abs(wrap(seen[3]-self.cube[3])) > radians(10)):
            return self.stop('observations disagree')
        self.cube = seen
        self.goal = goal_for(seen, self.offset)
        gx, gy, yaw = self.goal
        pos_error = hypot(gx-x, gy-y)
        angle_error = abs(wrap(yaw-a))
        gap = (seen[0]-x)*cos(yaw) + (seen[1]-y)*sin(yaw) - HALF
        self.last_check = (gap, pos_error, degrees(angle_error))
        if pos_error <= POS_TOL and angle_error <= ANG_TOL:
            return self.change('ARRIVED', now)
        if self.retries >= 2:
            return self.stop('verification outside tolerance')
        self.retries += 1
        return self.change('ALIGN' if pos_error <= POS_TOL else 'TURN', now)


def main():
    import argparse
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
    from rclpy.utilities import remove_ros_args
    from geometry_msgs.msg import Point, PoseStamped, Twist
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool, String

    parser = argparse.ArgumentParser(description='Gazebo vision docking')
    parser.add_argument('--drive', action='store_true', help='enable simulated motion')
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = rclpy.create_node('vision_dock', parameter_overrides=[Parameter('use_sim_time', value=True)])
    machine = Dock(args.drive)
    tuning = {}
    for attr, name, upper in [
            ('vmax', 'max_linear_mps', 1.), ('wmax', 'max_angular_rps', 2.),
            ('turn_kp', 'turn_kp', 20.), ('approach_kp', 'approach_kp', 20.),
            ('steering_kp', 'steering_kp', 20.), ('align_kp', 'align_kp', 20.)]:
        value = float(node.declare_parameter(name, getattr(machine, attr)).value)
        if not 0. < value <= upper:
            raise ValueError(f'Check parameter {name}: {value}')
        setattr(machine, attr, value)
        tuning[name] = value
    print('TUNING', json.dumps(tuning), flush=True)

    def time_s():
        return node.get_clock().now().nanoseconds * 1e-9

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    target_pub = node.create_publisher(PoseStamped, '/exam/vision/second_goal', 2)
    cube_pub = node.create_publisher(PoseStamped, '/exam/target_cube/pose_map', 5)
    status_pub = node.create_publisher(String, '/exam/mission/status', 5)
    arrived = node.create_publisher(Bool, '/exam/vision/arrived', latched)
    arrived.publish(Bool(data=False))
    # 预览模式不占用速度话题。
    cmd = node.create_publisher(Twist, CMD, 1) if args.drive else None
    history, received = deque(maxlen=120), {}
    speed = ZERO
    start_wall = last_print = monotonic()
    last_state = ''
    vision_count = None

    def read_pose(m):
        p = m.pose.position
        return p.x, p.y, angle_from(m.pose.orientation)

    def stamp(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def pose_msg(x, y, yaw, z=0., when=None):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = when if when is not None else node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.z = sin(yaw/2)
        msg.pose.orientation.w = cos(yaw/2)
        return msg

    def on_pose(m):
        if m.header.frame_id != 'map':
            return
        t = stamp(m)
        if history and t <= history[-1][0]:
            if t < history[-1][0]-0.5:
                machine.stop('clock reset, restart at spawn')
            return
        history.append((t, read_pose(m)))
        received['pose'] = t, monotonic()

    def on_odom(m):
        nonlocal speed
        speed = (m.twist.twist.linear.x, m.twist.twist.angular.z)
        received['odom'] = stamp(m), monotonic()

    def on_status(m):
        nonlocal vision_count
        try:
            info = json.loads(m.data)
            count = int(info['frame_count'])
            if count != vision_count:
                vision_count = count
                received['vision'] = time_s(), monotonic()
            if not info['detected']:
                machine.samples.clear()
        except (KeyError, ValueError, TypeError):
            return

    def on_cube(m):
        if not history or m.header.frame_id != 'exam_base_footprint':
            return
        t = stamp(m)
        ts, car = min(history, key=lambda pair: abs(pair[0]-t))
        if abs(t-ts) > 0.085 or time_s()-t > 0.35:
            return
        x, y, a = read_pose(m)
        z = m.pose.position.z
        if not (all(map(isfinite, (*car, x, y, a, z))) and 0.05 < z < 0.15):
            return
        ref = machine.cube[3] if machine.cube else None
        cube = to_map(car, (x, y, z, a), ref)
        cube_pub.publish(pose_msg(cube[0], cube[1], cube[3], cube[2], m.header.stamp))
        machine.observe(t, cube)

    node.create_subscription(PoseStamped, '/exam/localization/pose', on_pose, 5)
    node.create_subscription(Odometry, '/exam/drive_controller/odom', on_odom, qos_profile_sensor_data)
    node.create_subscription(PoseStamped, '/exam/target_cube/pose_base', on_cube, 5)
    node.create_subscription(String, '/exam/perception/status', on_status, 3)

    def on_offset(m):
        machine.set_offset(m.x, m.y)

    # 考核端的锁存指令和终端临时发送的普通指令都可以接收；重复偏移不重启。
    node.create_subscription(Point, '/exam/vision/target_offset', on_offset, latched)
    node.create_subscription(Point, '/exam/vision/target_offset', on_offset, 1)

    def tick():
        nonlocal last_print, last_state
        now, wall = time_s(), monotonic()
        car = history[-1][1] if history else (0., 0., 0.)
        fault = stream_fault(now, wall, received)
        conflict = node.count_publishers(CMD) > (1 if cmd is not None else 0)
        if conflict:
            machine.stop('another velocity publisher detected')
        if wall-start_wall < 1.2:
            fault = 'discovering ROS nodes'
        v, w = machine.step(now, car, speed, fault)
        if cmd is not None and not conflict:
            msg = Twist()
            msg.linear.x, msg.angular.z = v, w
            cmd.publish(msg)
        if machine.goal:
            target_pub.publish(pose_msg(*machine.goal))
        if machine.state != last_state:
            arrived.publish(Bool(data=machine.state == 'ARRIVED'))
        state = machine.state
        status_pub.publish(String(data=json.dumps(dict(track='vision', state=state,
            pose=car if history and all(map(isfinite,car)) else None, cmd_vel=[v,w],
            elapsed_s=max(0., now-machine.start) if machine.start is not None else 0.,
            error_msg=machine.error or fault), allow_nan=False)))
        if wall-last_print >= 1.0 or state != last_state:
            line = state
            if machine.start is not None:
                line += f'  elapsed={now-machine.start:.2f}s  retries={machine.retries}' 
            if machine.goal:
                gx, gy, ga = machine.goal
                line += f'  goal=({gx:.3f}, {gy:+.3f}) yaw={degrees(ga):+.1f} deg'
                line += f'  d={hypot(gx-car[0],gy-car[1]):.3f} m'
            if machine.last_check:
                gap, pe, ae = machine.last_check
                line += f'  gap={gap:.4f} m  pos_err={pe:.4f} m  yaw_err={ae:.2f} deg'
            print(line, machine.error or fault, flush=True)
            last_print, last_state = wall, state

    print('DRIVE enabled' if args.drive else 'PREVIEW only: no velocity publisher', flush=True)
    try:
        # 用墙钟唤醒看门狗，位姿和复核时间使用 ROS 仿真时钟。
        due = monotonic()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=max(0., due-monotonic()))
            if monotonic() >= due:
                tick()
                due = monotonic() + 0.04
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if cmd is not None and rclpy.ok() and node.count_publishers(CMD) <= 1:
            cmd.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
