"""RViz overlay for the video: room labels, robot status panel, speech bubble, live vitals over
patients, Code Blue ring, evacuation arrows, camera field of view. Publishes /chansi/hud."""
import json
import math
import textwrap

from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import ColorRGBA, Float32, String
from visualization_msgs.msg import Marker, MarkerArray

from .common import load_scenario, run_node

try:
    from rviz_2d_overlay_msgs.msg import OverlayText
except ImportError:
    OverlayText = None

ROOMS = [("PHARMACY", -11.25, 2.9), ("WARD A", -3.75, 2.9), ("WARD B", 3.75, 2.9),
         ("ICU", 11.25, 2.9), ("CHARGING", -11.25, -2.9), ("NURSE STATION", -3.75, -4.8),
         ("WARD C", 3.75, -2.9), ("ISOLATION", 11.25, -2.9), ("EXIT A", -14.4, 0.0),
         ("EXIT B", 14.4, 0.0)]


def rgba(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


class Hud(Node):
    def __init__(self):
        super().__init__("chansi_hud")
        self.declare_parameter("scenario", "")
        self.sc = load_scenario(self.get_parameter("scenario").value)
        self.state = {"state": "BOOT", "detail": ""}
        self.vitals = []
        self.uvc = {"on": False}
        self.load_g = 0.0
        self.speech, self.speech_t = "", -1e9
        self.t = 0.0
        self.create_subscription(String, "/chansi/state", lambda m: self._json(m, "state"), 10)
        self.create_subscription(String, "/chansi/vitals", self.on_vitals, 10)
        self.create_subscription(String, "/chansi/uvc/status", lambda m: self._json(m, "uvc"), 10)
        self.create_subscription(Float32, "/chansi/loadcell", lambda m: setattr(self, "load_g", m.data), 10)
        self.create_subscription(String, "/chansi/speech", self.on_speech, 10)
        self.pub = self.create_publisher(MarkerArray, "/chansi/hud", 10)
        if OverlayText is None:
            self.get_logger().warning("status panel falls back to a floating label; for the corner panel: "
                                      "sudo apt install ros-lyrical-rviz-2d-overlay-plugins")
        else:
            self.panel_pub = self.create_publisher(OverlayText, "/chansi/status_panel", 10)
        self.create_timer(0.1, self.tick)

    def _json(self, m, attr):
        try:
            setattr(self, attr, json.loads(m.data))
        except ValueError:
            pass

    def on_vitals(self, m):
        try:
            self.vitals = json.loads(m.data)["patients"]
        except (ValueError, KeyError):
            pass

    def on_speech(self, m):
        self.speech, self.speech_t = m.data, self.t

    # ---------------------------------------------------------------- helpers
    def _m(self, ns, mid, typ, frame="map"):
        m = Marker()
        m.header.frame_id = frame
        # stamp stays 0 = "latest transform"; stamping now() is ahead of TF and RViz rejects it
        m.ns, m.id, m.type, m.action = ns, mid, typ, Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def text(self, ns, mid, txt, x, y, z, size, color, frame="map"):
        m = self._m(ns, mid, Marker.TEXT_VIEW_FACING, frame)
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
        m.scale.z = size
        m.color = color
        m.text = txt
        return m

    def status_panel(self, arr):
        """Robot status in the top left corner of the 3D view, clear of the map and its labels."""
        st = self.state
        lines = [f"CHANSI  |  {st.get('state', '')}"]
        if st.get("detail"):
            lines += textwrap.wrap(st["detail"], 60)
        if self.uvc.get("on"):
            lines.append(f"UV-C {self.uvc['irradiance']:.0f} mW/cm2  @ {self.uvc['speed']:.2f} m/s "
                         f"(cap {self.uvc['speed_cap']:.2f})")
        lines.append(f"Tray {self.load_g:5.1f} g  {'LOCKED' if st.get('tray_locked', True) else 'UNLOCKED'}")
        col = rgba(1.0, 0.45, 0.45) if st.get("level") == "alarm" else rgba(1, 1, 1)
        if OverlayText is None:         # floating label above the robot instead
            arr.markers.append(self.text("robot", 0, "\n".join(lines) + "\n" * (len(lines) + 4),
                                         0, 0, 1.0, 0.32, col, "base_link"))
            return
        o = OverlayText(action=OverlayText.ADD, width=620, height=122, text_size=13.0,
                        horizontal_alignment=OverlayText.LEFT, vertical_alignment=OverlayText.TOP,
                        horizontal_distance=12, vertical_distance=8, line_width=2, font="Liberation Sans",
                        bg_color=rgba(0.05, 0.06, 0.09, 0.8), fg_color=col, text="\n".join(lines))
        self.panel_pub.publish(o)

    # ---------------------------------------------------------------- main
    def tick(self):
        self.t += 0.1
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)

        for k, (name, x, y) in enumerate(ROOMS):
            col = rgba(0.3, 1.0, 0.45) if name.startswith("EXIT") else rgba(1.0, 0.8, 0.86, 0.9)
            arr.markers.append(self.text("rooms", k, name, x, y, 2.2, 0.45, col))

        st = self.state
        # camera FOV wedge
        fov = self._m("fov", 0, Marker.LINE_STRIP, "camera_link")
        fov.scale.x = 0.02
        fov.color = rgba(0.35, 0.95, 1.0, 0.6)
        R, half = self.sc["vitals"]["max_range"], 1.5184 / 2
        fov.points = [Point(x=R * math.cos(half), y=R * math.sin(half)), Point(),
                      Point(x=R * math.cos(half), y=-R * math.sin(half))]
        arr.markers.append(fov)

        # vitals above every patient currently seen by the camera
        for k, p in enumerate(self.vitals):
            up = 0.75
            if p["lock"] < 1.0:
                txt, c = f"{p['name']}\nrPPG acquiring {int(p['lock'] * 100)}%", rgba(0.9, 0.9, 0.5)
            else:
                txt = f"{p['name']} {p['id']}\nHR {p['hr']:.0f} SpO2 {p['spo2']:.0f}% T {p['temp']:.1f}C"
                c = rgba(1.0, 0.2, 0.2) if p["critical"] else rgba(0.4, 1.0, 0.55)
                if p["critical"]:
                    up = 1.0            # clear of the "CODE BLUE" label
            arr.markers.append(self.text("vitals", k, txt, p["x"], p["y"] + up, 1.35, 0.4, c))

        # speech below the robot: a label is centred on its anchor, so blank lines push it down
        if self.t - self.speech_t < 6.0 and self.speech:
            said = textwrap.wrap(f'"{self.speech}"', 34)
            arr.markers.append(self.text("robot", 1, "\n" * (len(said) + 3) + "\n".join(said), 0, 0, 1.55, 0.4,
                                         rgba(0.6, 0.95, 1.0), "base_link"))
        self.status_panel(arr)

        # Code Blue ring
        alert = st.get("alert")
        if alert:
            pulse = 0.5 + 0.5 * math.sin(self.t * 6.0)
            ring = self._m("codeblue", 0, Marker.CYLINDER)
            ring.pose.position.x, ring.pose.position.y, ring.pose.position.z = alert["x"], alert["y"], 0.02
            ring.scale.x = ring.scale.y = 1.6 + 0.6 * pulse
            ring.scale.z = 0.02
            ring.color = rgba(1.0, 0.0, 0.0, 0.25 + 0.35 * pulse)
            arr.markers.append(ring)
            plate = self._m("codeblue", 2, Marker.CUBE)
            plate.pose.position.x, plate.pose.position.y, plate.pose.position.z = alert["x"], alert["y"], 1.8
            plate.scale.x, plate.scale.y, plate.scale.z = 3.1, 0.6, 0.01
            plate.color = rgba(0.08, 0.02, 0.02, 0.9)
            arr.markers.append(plate)
            arr.markers.append(self.text("codeblue", 1, "CODE BLUE", alert["x"], alert["y"], 1.9, 0.4,
                                         rgba(1, 1, 1)))

        # evacuation guidance
        evac = st.get("evac")
        if evac:
            f = self.sc["fire"]
            fire = self._m("evac", 0, Marker.CYLINDER)
            fire.pose.position.x, fire.pose.position.y, fire.pose.position.z = f["x"], f["y"], 0.05
            fire.scale.x = fire.scale.y = 2 * f["radius"]
            fire.scale.z = 0.05
            fire.color = rgba(1.0, 0.45, 0.0, 0.35)
            arr.markers.append(fire)
            arr.markers.append(self.text("evac", 1, "FIRE - EXIT B BLOCKED", f["x"], f["y"], 1.8, 0.35,
                                         rgba(1, 0.55, 0.1)))
            x0, y0 = evac["from"]
            x1, y1 = evac["to"]
            d = math.hypot(x1 - x0, y1 - y0)
            n = max(1, int(d / 1.2))
            phase = (self.t * 0.8) % 1.0
            for k in range(n):
                s = min(1.0, (k + phase) / n)
                s2 = min(1.0, s + 0.5 / max(d, 0.5))
                a = self._m("evac", 10 + k, Marker.ARROW)
                a.points = [Point(x=x0 + s * (x1 - x0), y=y0 + s * (y1 - y0), z=0.05),
                            Point(x=x0 + s2 * (x1 - x0), y=y0 + s2 * (y1 - y0), z=0.05)]
                a.scale.x, a.scale.y, a.scale.z = 0.12, 0.3, 0.25
                a.color = rgba(0.15, 1.0, 0.35, 0.9)
                arr.markers.append(a)
        self.pub.publish(arr)


def main():
    run_node(Hud)
