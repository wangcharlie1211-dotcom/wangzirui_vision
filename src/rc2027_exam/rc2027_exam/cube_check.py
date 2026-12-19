#!/usr/bin/env python3
"""RGB-D 单步实验：估计直立立方体在车体坐标系下的位姿。只发布观测，不发车速。
在已加载 Humble 的终端运行 python3 cube_check.py。按 Ctrl+C 结束。
假设目标未被截断，至少有一个完整竖直面，地面平坦。长度为米，角度为弧度。
"""
import math
import json
import numpy as np

SIDE = 0.20
BASE = 'exam_base_footprint'
OPTICAL = 'exam_camera_optical_frame'
# 来自已实测核对的相机安装参数。修改相机后需重新核对 TF。
PITCH = 0.261799
CAM = np.array([0.18, 0., 0.255])
c, s = math.cos(PITCH), math.sin(PITCH)
ROT = np.array([[0., -s, c], [-1., 0., 0.], [0., -c, -s]])
TOL = 0.005  # 面内点到平面最大距离


def backproject(mask, depth, K):
    """先按内参做反投影，然后把每行一个点的矩阵变换到车体系。"""
    v, u = np.nonzero((mask != 0) & np.isfinite(depth) & (depth > 0.05) & (depth < 5.0))
    Z = depth[v, u].astype(float)
    X = (u - K[0, 2]) * Z / K[0, 0]
    Y = (v - K[1, 2]) * Z / K[1, 1]
    optical = np.column_stack((X, Y, Z))
    return optical @ ROT.T + CAM


def fit_face(points):
    """返回 (估计中心, 朝内法向角, 面内点数, 拟合均方根误差)。拟合失败返回 None。"""
    if len(points) < 50:
        return None
    # 排除地面与顶面。竖直面沿 z 方向看下去是一条直线。
    xys = points[(points[:, 2] > 0.018) & (points[:, 2] < SIDE - 0.025), :2]
    if len(xys) < 35:
        return None
    # RANSAC：反复选两个相距较远的点，用支持点最多的直线初始化。
    rng = np.random.default_rng(42)
    sample = xys[rng.choice(len(xys), min(800, len(xys)), replace=False)]
    best = 0
    for i, j in rng.integers(len(sample), size=(90, 2)):
        dx, dy = sample[j] - sample[i]
        length = math.hypot(dx, dy)
        if length < 0.06:
            continue
        n = np.array([-dy, dx]) / length
        b = sample[i] @ n
        count = np.count_nonzero(np.abs(sample @ n - b) < TOL)
        if count > best:
            best, normal, offset = count, n, b
    if best < 0.43 * len(sample):
        return None
    # 仅用这个面的点做 SVD。最小奇异值对应的方向近似垂直于面。
    for _ in range(2):
        face = xys[np.abs(xys @ normal - offset) < TOL]
        if len(face) < 25:
            return None
        origin = face.mean(axis=0)
        _, _, vt = np.linalg.svd(face - origin, full_matrices=False)
        normal = vt[-1]
        offset = np.median(face @ normal)
    # 取从镜头指向物体内部的法向，消除 ± 符号歧义。
    if offset - CAM[:2] @ normal < 0:
        normal, offset = -normal, -offset
    tangent = np.array([-normal[1], normal[0]])
    on_face = np.abs(points[:, :2] @ normal - offset) < TOL
    surface = points[on_face & (points[:, 2] > -0.015) & (points[:, 2] < SIDE + 0.015)]
    if len(surface) < 30:
        return None
    # 两侧边缘的中点比所有可见点的均值更适合作为面中心。
    lo, hi = np.percentile(surface[:, :2] @ tangent, [1, 99])
    bottom, top = np.percentile(surface[:, 2], [1, 99])
    if not (0.145 < hi - lo < 0.24 and 0.13 < top - bottom < 0.23):
        return None
    middle = normal * offset + tangent * (lo + hi) / 2
    center_xy = middle + normal * SIDE / 2
    center = np.array([center_xy[0], center_xy[1], (top + bottom) / 2])
    yaw = math.atan2(normal[1], normal[0])
    rms = float(np.sqrt(np.mean((face @ normal - offset) ** 2)))
    return center, yaw, len(face), rms


def detect(bgr, depth, K):
    import cv2
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (0, 100, 50), (10, 255, 255))
    mask |= cv2.inRange(hsv, (170, 100, 50), (179, 255, 255))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in sorted(contours, key=cv2.contourArea, reverse=True):
        if cv2.contourArea(contour) < 50:
            break
        x, y, w, h = cv2.boundingRect(contour)
        if x == 0 or y == 0 or x+w >= bgr.shape[1] or y+h >= bgr.shape[0]:
            continue
        region = np.zeros_like(mask)
        cv2.drawContours(region, [contour], -1, 255, -1)
        points = backproject(region & mask, depth, K)
        result = fit_face(points)
        if result is not None:
            return result, (x, y, w, h), len(points)
    return None, None, 0


def main():
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data as sensor_qos
    from rclpy.executors import ExternalShutdownException
    from sensor_msgs.msg import Image, CameraInfo
    from geometry_msgs.msg import PoseStamped
    from visualization_msgs.msg import Marker
    from std_msgs.msg import String
    from cv_bridge import CvBridge
    from rclpy.duration import Duration
    from time import monotonic

    rclpy.init()
    node = rclpy.create_node('cube_check', cli_args=['--ros-args', '-p', 'use_sim_time:=true'])
    bridge = CvBridge()
    debug = node.create_publisher(Image, '/exam/perception/debug_image', sensor_qos)
    marker = node.create_publisher(Marker, '/exam/target_cube/marker', 10)
    poses = node.create_publisher(PoseStamped, '/exam/target_cube/pose_base', 10)
    status = node.create_publisher(String, '/exam/perception/status', 10)
    pending = {}
    count = 0
    last_log = 0.0
    last_pair = monotonic()

    def process(rgb, depth_msg, info):
        nonlocal count, last_log, last_pair
        last_pair = monotonic()
        count += 1
        img = bridge.imgmsg_to_cv2(rgb, 'bgr8').copy()
        K = np.asarray(info.k).reshape(3, 3)
        if (depth_msg.encoding != '32FC1' or (rgb.height, rgb.width) !=
                (depth_msg.height, depth_msg.width) or min(K[0, 0], K[1, 1]) <= 0
                or any(m.header.frame_id != OPTICAL for m in [rgb, depth_msg, info])):
            raise ValueError('Check camera frame_id, K, resolution and depth encoding.')
        depth = bridge.imgmsg_to_cv2(depth_msg, 'passthrough')
        result, box, total = detect(img, depth, K)
        mark = Marker()
        mark.header.stamp = rgb.header.stamp
        mark.header.frame_id = BASE
        mark.ns, mark.id = 'cube_check', 0
        mark.action = Marker.DELETE
        label = 'No valid cube'
        confidence = 0.0
        if result is not None:
            (x, y, z), yaw, n, error = result
            a, b, w, h = box
            cv2.rectangle(img, (a, b), (a+w-1, b+h-1), (0, 255, 0), 2)
            cv2.circle(img, (a+w//2, b+h//2), 2, (0, 255, 0), -1)
            pose = PoseStamped()
            pose.header = mark.header
            p, q = pose.pose.position, pose.pose.orientation
            p.x, p.y, p.z = float(x), float(y), float(z)
            q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)
            poses.publish(pose)
            mark.type, mark.action, mark.pose = Marker.CUBE, Marker.ADD, pose.pose
            mark.scale.x = mark.scale.y = mark.scale.z = SIDE
            mark.color.r, mark.color.g, mark.color.b, mark.color.a = 0., 1., 0.65, 0.46
            mark.lifetime = Duration(seconds=0.6).to_msg()
            label = f'xyz {x:.3f} {y:+.3f} {z:.3f} m'
            detail = f'yaw {math.degrees(yaw):+.1f} deg  inliers {n}'
            cv2.putText(img, detail, (5, 38), 0, 0.44, (0, 255, 255), 1)
            # 工程质量指标，并非统计意义上的概率。
            confidence = min(1., n / 120.) * max(0., 1. - error / TOL)
        marker.publish(mark)
        status.publish(String(data=json.dumps(dict(detected=result is not None,
            confidence=confidence, valid_depth_points=total, frame_count=count))))
        cv2.putText(img, label, (5, 18), 0, 0.48, (0, 255, 0), 1)
        out = bridge.cv2_to_imgmsg(img, 'bgr8')
        out.header = rgb.header
        debug.publish(out)
        if monotonic() - last_log >= 1:
            print(label, detail if result is not None else '', flush=True)
            last_log = monotonic()

    def receive(key, msg):
        t = msg.header.stamp
        stamp = (t.sec, t.nanosec)
        group = pending.setdefault(stamp, {})
        group[key] = msg
        if len(group) == 3:
            process(**pending.pop(stamp))
        while len(pending) > 12:
            pending.pop(next(iter(pending)))

    for key, kind, topic in [('rgb', Image, 'image_raw'), ('depth_msg', Image, 'depth/image_raw'),
                            ('info', CameraInfo, 'camera_info')]:
        node.create_subscription(kind, '/exam/camera/' + topic,
                                 lambda msg, k=key: receive(k, msg), sensor_qos)
    print('Waiting for synchronized RGB, depth and camera_info ...', flush=True)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.25)
            if monotonic() - last_pair > 4.0:
                print('No synchronized frames. Check Gazebo pause, camera topics and stamps.', flush=True)
                last_pair = monotonic()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
