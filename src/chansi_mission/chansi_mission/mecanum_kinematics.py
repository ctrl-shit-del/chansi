"""cmd_vel -> four mecanum wheel speeds.

The base itself is moved holonomically by Gazebo's VelocityControl system; this node spins
the wheels with the correct inverse kinematics so the motion reads as real mecanum drive on camera.
"""
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64

from .common import run_node

R = 0.05            # wheel radius
LX, LY = 0.095, 0.122


class MecanumKinematics(Node):
    def __init__(self):
        super().__init__("mecanum_kinematics")
        self.pubs = {w: self.create_publisher(Float64, f"/chansi/wheel_{w}/cmd", 10)
                     for w in ("fl", "fr", "rl", "rr")}
        self.last = self.get_clock().now()
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd, 10)
        self.create_timer(0.25, self.watchdog)

    def on_cmd(self, t: Twist):
        self.last = self.get_clock().now()
        vx, vy, wz = t.linear.x, t.linear.y, t.angular.z
        k = LX + LY
        w = {
            "fl": (vx - vy - k * wz) / R,
            "fr": (vx + vy + k * wz) / R,
            "rl": (vx + vy - k * wz) / R,
            "rr": (vx - vy + k * wz) / R,
        }
        for name, val in w.items():
            self.pubs[name].publish(Float64(data=val))

    def watchdog(self):
        # stop the wheel animation if cmd_vel goes quiet
        if (self.get_clock().now() - self.last).nanoseconds > 5e8:
            for p in self.pubs.values():
                p.publish(Float64(data=0.0))


def main():
    run_node(MecanumKinematics)
