"""Simulated contact-free vitals (rPPG heart rate / SpO2 + thermal temperature).

A patient's vitals are "acquired" only when their face is inside the head camera's field of view,
within range, with clear line of sight on the occupancy map, for a short dwell time. That way the
Code Blue interrupt in the video is triggered by what the robot can actually see.

Publishes /chansi/vitals (std_msgs/String, JSON):
  {"stamp": t, "patients": [{"id","name","x","y","hr","spo2","temp","lock","critical"}]}
"""
import math
import random

from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from .common import dumps, load_scenario, run_node, wrap, yaw_from_quat

HFOV = 1.5184  # rad, matches the URDF camera


class VitalsSim(Node):
    def __init__(self):
        super().__init__("vitals_sim")
        self.declare_parameter("scenario", "")
        sc = load_scenario(self.get_parameter("scenario").value)
        self.cfg = sc["vitals"]
        self.patients = sc["patients"]
        self.dwell = {p["id"]: 0.0 for p in self.patients}
        self.grid = None
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, q)
        self.pub = self.create_publisher(String, "/chansi/vitals", 10)
        self.dt = 0.2
        self.create_timer(self.dt, self.tick)

    def on_map(self, m):
        self.grid = m

    def los(self, x0, y0, x1, y1):
        """True if no occupied cell between the camera and the face (2D)."""
        g = self.grid
        if g is None:
            return True
        res, ox, oy, w, h = g.info.resolution, g.info.origin.position.x, g.info.origin.position.y, \
            g.info.width, g.info.height
        dist = math.hypot(x1 - x0, y1 - y0)
        n = int(dist / (res * 0.5)) + 1
        for k in range(1, n):
            t = k / n
            if dist * (1.0 - t) < 1.3:      # ignore the patient's own bed / body footprint
                break
            i = int((x0 + t * (x1 - x0) - ox) / res)
            j = int((y0 + t * (y1 - y0) - oy) / res)
            if 0 <= i < w and 0 <= j < h and g.data[j * w + i] > 65:
                return False
        return True

    def tick(self):
        try:
            tr = self.tf.lookup_transform("map", "camera_link", Time(), timeout=Duration(seconds=0.05))
        except Exception:
            return
        cx, cy = tr.transform.translation.x, tr.transform.translation.y
        cyaw = yaw_from_quat(tr.transform.rotation)
        out = []
        for p in self.patients:
            dx, dy = p["x"] - cx, p["y"] - cy
            d = math.hypot(dx, dy)
            ang = abs(wrap(math.atan2(dy, dx) - cyaw))
            visible = d <= self.cfg["max_range"] and ang <= HFOV / 2 and self.los(cx, cy, p["x"], p["y"])
            self.dwell[p["id"]] = min(self.dwell[p["id"]] + self.dt, 10.0) if visible else 0.0
            if not visible:
                continue
            lock = min(1.0, self.dwell[p["id"]] / self.cfg["dwell_to_lock"])
            hr = p["hr"] + random.gauss(0, 1.2)
            spo2 = min(100.0, p["spo2"] + random.gauss(0, 0.4))
            temp = p["temp"] + random.gauss(0, 0.05)
            critical = lock >= 1.0 and (hr < self.cfg["hr_critical_low"] or hr > self.cfg["hr_critical_high"]
                                        or spo2 < self.cfg["spo2_critical"])
            out.append({"id": p["id"], "name": p["name"], "x": p["x"], "y": p["y"],
                        "hr": round(hr, 1), "spo2": round(spo2, 1), "temp": round(temp, 1),
                        "range": round(d, 2), "lock": round(lock, 2), "critical": bool(critical)})
        self.pub.publish(String(data=dumps({"stamp": self.get_clock().now().nanoseconds * 1e-9,
                                            "patients": out})))


def main():
    run_node(VitalsSim)
