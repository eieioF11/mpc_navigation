#!/usr/bin/env python3
"""
Lightweight diagonal trot-gait leg animator for the simulated quadruped (nav_quadruped).
Subscribes to /odom (and /cmd_vel) and publishes hip/knee joint position targets to Gazebo
via ros_gz_bridge so the 4 articulated legs trot realistically in sync with robot motion.
"""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64


class QuadrupedGaitNode(Node):
    def __init__(self):
        super().__init__('quadruped_gait_node')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('rate_hz', 50.0)

        odom_topic = self.get_parameter('odom_topic').get_parameter_value().string_value
        cmd_topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        rate_hz = max(10.0, self.get_parameter('rate_hz').get_parameter_value().double_value)

        self.legs = ('fl', 'fr', 'rl', 'rr')
        self.hip_pubs = {}
        self.knee_pubs = {}
        for leg in self.legs:
            self.hip_pubs[leg] = self.create_publisher(Float64, f'/quadruped/joint/{leg}_hip/cmd_pos', 10)
            self.knee_pubs[leg] = self.create_publisher(Float64, f'/quadruped/joint/{leg}_knee/cmd_pos', 10)

        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.phase = 0.0
        self.dt = 1.0 / rate_hz

        self.create_subscription(Odometry, odom_topic, self._odom_cb, 10)
        self.create_subscription(Twist, cmd_topic, self._cmd_cb, 10)
        self.timer = self.create_timer(self.dt, self._step)

    def _odom_cb(self, msg: Odometry):
        self.vx = msg.twist.twist.linear.x
        self.vy = msg.twist.twist.linear.y
        self.wz = msg.twist.twist.angular.z

    def _cmd_cb(self, msg: Twist):
        # Blend in cmd_vel slightly for crisp startup response
        if abs(self.vx) < 0.02 and abs(self.vy) < 0.02 and abs(self.wz) < 0.02:
            self.vx = 0.5 * msg.linear.x
            self.vy = 0.5 * msg.linear.y
            self.wz = 0.5 * msg.angular.z

    def _step(self):
        speed = math.hypot(self.vx, self.vy) + 0.32 * abs(self.wz)
        active = min(1.0, speed / 0.15)
        freq = 2.0 + min(2.2, speed * 2.4)
        self.phase = (self.phase + 2.0 * math.pi * freq * self.dt) % (2.0 * math.pi)

        # Diagonal trot pairs: (FL, RR) at phase, (FR, RL) at phase + pi
        phase_map = {
            'fl': self.phase,
            'rr': self.phase,
            'fr': self.phase + math.pi,
            'rl': self.phase + math.pi,
        }
        dir_sign = -1.0 if self.vx < -0.05 else 1.0
        base_hip = 0.42
        base_knee = -0.84

        for leg in self.legs:
            ph = phase_map[leg]
            swing = math.sin(ph)
            lift = max(0.0, math.cos(ph))
            hip_ang = base_hip + active * dir_sign * 0.28 * swing
            knee_ang = base_knee - active * 0.36 * lift

            m_hip = Float64()
            m_hip.data = hip_ang
            m_knee = Float64()
            m_knee.data = knee_ang
            self.hip_pubs[leg].publish(m_hip)
            self.knee_pubs[leg].publish(m_knee)


def main():
    rclpy.init()
    node = QuadrupedGaitNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
