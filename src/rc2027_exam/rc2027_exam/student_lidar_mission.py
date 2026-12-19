"""Starter mission node. Implement localization/SLAM and closed-loop planning."""
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String

from .ros_contract import CMD, GOAL, LATCHED, POSE, STATUS, now, pose2, status


class LidarMission(Node):
    def __init__(self):
        super().__init__('student_lidar_mission')
        self.pose = None
        self.goal = None
        self.start = now(self)
        self.create_subscription(PoseStamped, POSE, self.receive_pose, 10)
        self.create_subscription(PoseStamped, GOAL, self.receive_goal, LATCHED)
        self.cmd = self.create_publisher(Twist, CMD, 10)
        self.arrived = self.create_publisher(Bool, '/exam/nav/arrived', LATCHED)
        self.arrived.publish(Bool(data=False))
        self.status = self.create_publisher(String, STATUS, 10)
        self.create_timer(.05, self.tick)

    def receive_goal(self, message):
        self.goal = message

    def receive_pose(self, message):
        self.pose = message

    def tick(self):
        # TODO: check pose freshness, request/replan a path and stop on arrival/fault.
        command = Twist()
        self.cmd.publish(command)
        pose = pose2(self.pose.pose) if self.pose else None
        self.status.publish(status('lidar', 'waiting', pose, command, now(self) - self.start))


def main():
    rclpy.init()
    node = LidarMission()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
