#!/usr/bin/env python3
"""容器内：订阅 /cmd_vel 和 /estop，通过 UDP 发给宿主机上的 SportClient 桥。"""
import socket, struct, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32

UDP_ADDR = ('127.0.0.1', 9998)

class Sender(Node):
    def __init__(self):
        super().__init__('cmd_vel_udp')
        self.vx = self.vy = self.wz = 0.0
        self.estop = False
        self.speed_limit = 0.5
        self.align_enabled = False
        self.align_cmd = (0.0, 0.0, 0.0)
        self.align_t = 0.0
        self.last = self.get_clock().now()
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, qos_profile_sensor_data)
        self.create_subscription(Bool, '/estop', self.on_estop, 10)
        self.create_subscription(Float32, '/speed_limit', self.on_speed, 10)
        self.create_subscription(Bool, '/align_enable', self.on_align_enable, 10)
        self.create_subscription(Twist, '/align_cmd_vel', self.on_align_cmd, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info('cmd_vel_udp ready -> 127.0.0.1:9998')

    def on_cmd(self, m):
        self.vx, self.vy, self.wz = m.linear.x, m.linear.y, m.angular.z
        self.last = self.get_clock().now()

    def on_estop(self, m):
        self.estop = m.data

    def on_speed(self, m):
        self.speed_limit = max(0.1, min(1.0, m.data))

    def on_align_enable(self, m):
        self.align_enabled = m.data

    def on_align_cmd(self, m):
        self.align_cmd = (m.linear.x, m.linear.y, m.angular.z)
        self.align_t = self.get_clock().now().nanoseconds / 1e9

    def tick(self):
        now = self.get_clock().now().nanoseconds / 1e9
        stale = (self.get_clock().now() - self.last).nanoseconds / 1e9 > 0.5
        if self.align_enabled:
            fresh = (now - self.align_t) < 0.3
            ax, ay, az = self.align_cmd if fresh else (0.0, 0.0, 0.0)
            L = self.speed_limit
            ax = max(-L, min(L, ax)); ay = max(-L, min(L, ay)); az = max(-L, min(L, az))
            self.sock.sendto(struct.pack('fff?3x', ax, ay, az, self.estop), UDP_ADDR)
            return
        vx = 0.0 if (stale or self.estop) else self.vx
        vy = 0.0 if (stale or self.estop) else self.vy
        wz = 0.0 if (stale or self.estop) else self.wz
        L = self.speed_limit
        vx = max(-L, min(L, vx)); vy = max(-L, min(L, vy)); wz = max(-L, min(L, wz))
        self.sock.sendto(struct.pack('fff?3x', vx, vy, wz, self.estop), UDP_ADDR)

def main():
    rclpy.init(); rclpy.spin(Sender()); rclpy.shutdown()

if __name__ == '__main__':
    main()
