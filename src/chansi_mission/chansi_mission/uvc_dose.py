"""Concurrent 'shadow-masked' UV-C floor disinfection model (patent claim 4).

Irradiance is modulated with ground speed so every floor cell under the array receives the target
dose:  dose = I * dwell = I * L / v  ->  I = D_target * v / L  (clamped to the lamp's range).
When I would exceed the lamp maximum the node publishes a Nav2 speed limit instead, so the robot
slows down rather than under-dosing. Accumulated dose is published as an OccupancyGrid
(0-100 % of target) for RViz.

Subscribes: /odom, TF map->base_link, /chansi/uvc/enable (Bool)
Publishes:  /chansi/uvc/dose (OccupancyGrid), /chansi/uvc/status (String JSON), /speed_limit
"""
import math

import numpy as np
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from .common import dumps, load_scenario, run_node, yaw_from_quat

RES = 0.1
X0, Y0, W, H = -16.0, -9.0, 320, 180


class UvcDose(Node):
    def __init__(self):
        super().__init__("uvc_dose")
        self.declare_parameter("scenario", "")
        cfg = load_scenario(self.get_parameter("scenario").value)["uvc"]
        self.D = float(cfg["target_dose"])
        self.Imax = float(cfg["max_irradiance"])
        self.Imin = 1.0
        self.fl, self.fw = cfg["footprint"]
        self.dose = np.zeros((H, W), dtype=np.float32)
        self.enabled = False
        self.speed = 0.0
        self.irr = 0.0
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(Bool, "/chansi/uvc/enable", self.on_enable, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grid_pub = self.create_publisher(OccupancyGrid, "/chansi/uvc/dose", latched)
        self.status_pub = self.create_publisher(String, "/chansi/uvc/status", 10)
        self.limit_pub = self.create_publisher(SpeedLimit, "/speed_limit", 10)
        self.dt = 0.1
        self.create_timer(self.dt, self.tick)
        self.create_timer(0.5, self.publish_grid)
        # max speed at which full irradiance still delivers the target dose
        self.v_cap = self.Imax * (self.fl * 100.0) / self.D / 100.0   # m/s (cm units cancel)

    def on_enable(self, m):
        if m.data != self.enabled:
            self.get_logger().info(f"UV-C array {'ON' if m.data else 'OFF'} "
                                   f"(speed cap {self.v_cap:.2f} m/s for {self.D} mJ/cm2)")
        self.enabled = m.data
        lim = SpeedLimit()
        lim.percentage = False
        lim.speed_limit = self.v_cap if self.enabled else 0.0   # 0 = no limit
        self.limit_pub.publish(lim)

    def on_odom(self, m):
        self.speed = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)

    def tick(self):
        if not self.enabled:
            self.irr = 0.0
            self.status_pub.publish(String(data=dumps({"on": False})))
            return
        # I [mW/cm2] = D [mJ/cm2] * v [cm/s] / L [cm]
        v = max(self.speed, 0.0)
        self.irr = min(self.Imax, max(self.Imin, self.D * (v * 100.0) / (self.fl * 100.0)))
        try:
            tr = self.tf.lookup_transform("map", "base_link", Time(), timeout=Duration(seconds=0.05))
        except Exception:
            return
        x, y = tr.transform.translation.x, tr.transform.translation.y
        yaw = yaw_from_quat(tr.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        # accumulate dose over the array footprint
        n_l, n_w = int(self.fl / RES * 2) + 1, int(self.fw / RES * 2) + 1
        hit = set()
        for a in range(n_l):
            for b in range(n_w):
                lx = -self.fl / 2 + self.fl * a / max(1, n_l - 1)
                ly = -self.fw / 2 + self.fw * b / max(1, n_w - 1)
                i = int((x + c * lx - s * ly - X0) / RES)
                j = int((y + s * lx + c * ly - Y0) / RES)
                if 0 <= i < W and 0 <= j < H:
                    hit.add((j, i))
        # a cell under the array receives I*dt; at speed v it stays under it for L/v -> dose = I*L/v
        for (j, i) in hit:
            self.dose[j, i] += self.irr * self.dt
        self.status_pub.publish(String(data=dumps({
            "on": True, "irradiance": round(self.irr, 1), "speed": round(self.speed, 2),
            "speed_cap": round(self.v_cap, 2), "target": self.D})))

    def publish_grid(self):
        g = OccupancyGrid()
        g.header.frame_id = "map"
        g.header.stamp = self.get_clock().now().to_msg()
        g.info.resolution = RES
        g.info.width, g.info.height = W, H
        g.info.origin.position.x, g.info.origin.position.y = X0, Y0
        g.info.origin.orientation.w = 1.0
        pct = np.clip(self.dose / self.D * 100.0, 0, 100).astype(np.int8)
        pct[self.dose <= 0.0] = -1      # untouched floor stays transparent-ish
        g.data = pct.flatten().tolist()
        self.grid_pub.publish(g)


def main():
    run_node(UvcDose)
