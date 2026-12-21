"""CHANSI mission state machine - the scripted demo for the prototype video.

Scenario (param `scenario`):
  full        dock -> pharmacy pick -> Ward B MedID handover -> (en route to ICU) Code Blue
              -> fire evacuation -> dock
  delivery    dock -> pharmacy -> Ward B handover -> dock
  codeblue    drive the corridor until the collapsed visitor is detected, then Code Blue
  evacuation  fire alarm from the dock: guide to the safe exit, back to dock

Other params:
  auto_auth (bool, default true)   simulate the patient tapping the RFID wristband after 2.5 s.
                                   false -> wait for `ros2 topic pub --once /chansi/medid/scan
                                   std_msgs/String "data: MRN-2047"`
  inject_dose_error (bool)         patient removes the wrong amount -> load-cell mismatch alarm
  tts (bool)                       speak lines with espeak-ng/spd-say if installed
  world (str, "hospital")          Gazebo world name (for spawning/removing the cup)

Events you can trigger live: /chansi/code_blue/ack (std_msgs/Empty), /chansi/fire_alarm (Empty).
"""
import math
import shutil
import subprocess
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, Empty, Float32, Float64, String
from tf2_ros import Buffer, TransformException, TransformListener

from . import arm_ik
from .common import dumps, load_scenario, quat_from_yaw, smoothstep, wrap, yaw_from_quat

JOINTS = ["neck_joint", "tray_joint", "beacon_joint", "arm_j1", "arm_j2", "arm_j3", "arm_j4",
          "finger_l_joint", "finger_r_joint"]
ARM = ["arm_j1", "arm_j2", "arm_j3", "arm_j4"]
FINGER_OPEN, FINGER_CLOSED = 0.018, 0.0125
TRAY_OUT = 0.12

CUP_SDF = (
    "<?xml version='1.0'?><sdf version='1.9'><model name='med_cup'><link name='link'>"
    "<inertial><mass>0.05</mass><inertia><ixx>1.2e-5</ixx><iyy>1.2e-5</iyy><izz>7e-6</izz>"
    "<ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>"
    "<collision name='c'><geometry><cylinder><radius>0.017</radius><length>0.05</length></cylinder>"
    "</geometry><surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>"
    "<visual name='v'><geometry><cylinder><radius>0.017</radius><length>0.05</length></cylinder></geometry>"
    "<material><ambient>0.98 0.98 0.98 1</ambient><diffuse>0.98 0.98 0.98 1</diffuse></material></visual>"
    "<visual name='cap'><pose>0 0 0.027 0 0 0</pose><geometry><cylinder><radius>0.018</radius>"
    "<length>0.006</length></cylinder></geometry><material><ambient>0.9 0.4 0.55 1</ambient>"
    "<diffuse>0.9 0.4 0.55 1</diffuse></material></visual>"
    "<visual name='label'><pose>0 0 0.0 0 0 0</pose><geometry><cylinder><radius>0.0175</radius>"
    "<length>0.018</length></cylinder></geometry><material><ambient>0.3 0.6 0.9 1</ambient>"
    "<diffuse>0.3 0.6 0.9 1</diffuse></material></visual>"
    "</link></model></sdf>")


class Interrupted(Exception):
    pass


class Mission(Node):
    def __init__(self):
        super().__init__("chansi_mission")
        for name, default in (("scenario", "full"), ("scenario_file", ""), ("auto_auth", True),
                              ("inject_dose_error", False), ("tts", False), ("world", "hospital"),
                              ("start_delay", 3.0)):
            self.declare_parameter(name, default)
        p = lambda n: self.get_parameter(n).value  # noqa: E731
        self.mode = p("scenario")
        self.sc = load_scenario(p("scenario_file"))
        self.auto_auth = p("auto_auth")
        self.inject_error = p("inject_dose_error")
        self.tts = p("tts")
        self.world = p("world")
        self.start_delay = p("start_delay")

        cb = ReentrantCallbackGroup()
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, "navigate_to_pose", callback_group=cb)
        self.clear_srvs = [self.create_client(ClearEntireCostmap, s, callback_group=cb) for s in
                           ("/global_costmap/clear_entirely_global_costmap",
                            "/local_costmap/clear_entirely_local_costmap")]
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.state_pub = self.create_publisher(String, "/chansi/state", 10)
        self.alert_pub = self.create_publisher(String, "/chansi/alert", 10)
        self.speech_pub = self.create_publisher(String, "/chansi/speech", 10)
        self.load_pub = self.create_publisher(Float32, "/chansi/loadcell", 10)
        self.uv_pub = self.create_publisher(Bool, "/chansi/uvc/enable", 10)
        self.cup_detach = self.create_publisher(Empty, "/chansi/cup/detach", 10)
        self.jpub = {j: self.create_publisher(Float64, f"/chansi/{j}/cmd", 10) for j in JOINTS}
        # must match the <initial_position> values in the URDF controllers
        self.jpos = {j: 0.0 for j in JOINTS}
        self.jpos.update(dict(zip(ARM, arm_ik.STOW)))
        self.jpos.update({"finger_l_joint": FINGER_OPEN, "finger_r_joint": FINGER_OPEN})
        self.jlock = threading.Lock()

        self.create_subscription(String, "/chansi/vitals", self.on_vitals, 10, callback_group=cb)
        self.create_subscription(String, "/chansi/medid/scan", self.on_scan, 10, callback_group=cb)
        self.create_subscription(Empty, "/chansi/code_blue/ack", lambda _: self._set("cb_ack"), 10,
                                 callback_group=cb)
        self.create_subscription(Empty, "/chansi/fire_alarm", lambda _: self._set("fire"), 10,
                                 callback_group=cb)
        self.flags = {"cb_ack": False, "fire": False}
        self.scan_id = None
        self.critical = None            # patient dict that triggered Code Blue
        self.critical_since = {}
        self.handled_critical = set()
        self.visible = {}
        self.watch_vitals = False
        self.status = {"state": "BOOT", "detail": "", "tray_locked": True, "level": "info"}
        self.load_g = 0.0
        self.create_timer(0.2, self._heartbeat, callback_group=cb)

    # ================================================================== infra
    def _set(self, k):
        self.flags[k] = True

    # All mission timing runs on the node clock (sim time). On the wall clock the script outruns the
    # arm and wheels whenever Gazebo is slower than real time, e.g. with the GUI and RViz open.
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def sleep(self, seconds):
        end = self.now() + seconds
        while self.now() < end and rclpy.ok():
            time.sleep(0.002)

    def _heartbeat(self):
        self.state_pub.publish(String(data=dumps(self.status)))
        self.load_pub.publish(Float32(data=float(self.load_g)))

    def set_state(self, state, detail="", **kw):
        self.status.update({"state": state, "detail": detail, **kw})
        self.status.setdefault("level", "info")
        self.get_logger().info(f"[{state}] {detail}")

    def say(self, text):
        self.speech_pub.publish(String(data=text))
        self.get_logger().info(f'  CHANSI says: "{text}"')
        if self.tts:
            for exe in ("espeak-ng", "espeak", "spd-say"):
                if shutil.which(exe):
                    subprocess.Popen([exe, text], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    break

    def pose(self, frame="base_link"):
        t = self.tf.lookup_transform("map", frame, Time(), timeout=Duration(seconds=0.5))
        return (t.transform.translation.x, t.transform.translation.y, t.transform.translation.z,
                yaw_from_quat(t.transform.rotation))

    def gz(self, service, reqtype, req):
        if not shutil.which("gz"):
            self.get_logger().warning("gz CLI not found; skipping " + service)
            return False
        cmd = ["gz", "service", "-s", f"/world/{self.world}/{service}", "--reqtype", reqtype,
               "--reptype", "gz.msgs.Boolean", "--timeout", "3000", "--req", req]
        r = subprocess.run(cmd, capture_output=True, text=True)
        ok = "true" in r.stdout
        if not ok:
            self.get_logger().warning(f"gz {service} failed: {r.stdout.strip()} {r.stderr.strip()}")
        return ok

    # ================================================================== vitals / events
    def on_vitals(self, m):
        import json
        try:
            pts = json.loads(m.data)["patients"]
        except (ValueError, KeyError):
            return
        now = self.now()
        self.visible = {p["id"]: p for p in pts}
        for p in pts:
            if p["critical"] and p["id"] not in self.handled_critical:
                t0 = self.critical_since.setdefault(p["id"], now)
                if now - t0 > 1.0 and self.watch_vitals and self.critical is None:
                    self.critical = p
            else:
                self.critical_since.pop(p["id"], None)

    def on_scan(self, m):
        self.scan_id = m.data.strip()

    def check_interrupt(self):
        if self.watch_vitals and self.critical is not None:
            raise Interrupted()

    # ================================================================== motion
    def stop(self):
        for _ in range(3):
            self.cmd_pub.publish(Twist())
            self.sleep(0.02)

    def travel_bearing(self, heading, last_xy, centre):
        """Direction of travel relative to the body. The base often strafes, so a head sweep centred
        on the body would look at the walls instead of where the robot is going."""
        try:
            t = self.tf.lookup_transform("odom", "base_link", Time()).transform
        except TransformException:
            return heading, last_xy, centre
        x, y = t.translation.x, t.translation.y
        if last_xy is None:
            last_xy = (x, y)
        elif math.hypot(x - last_xy[0], y - last_xy[1]) > 0.15:
            heading, last_xy = math.atan2(y - last_xy[1], x - last_xy[0]), (x, y)
        if heading is not None:
            centre = wrap(heading - yaw_from_quat(t.rotation))
        return heading, last_xy, centre

    def goto(self, p, label, sweep_neck=False, uv=True):
        """Nav2 NavigateToPose. Raises Interrupted on Code Blue (if vitals watching is on)."""
        self.uv_pub.publish(Bool(data=uv))
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = float(p["x"]), float(p["y"])
        q = quat_from_yaw(p["yaw"])
        (goal.pose.pose.orientation.x, goal.pose.pose.orientation.y,
         goal.pose.pose.orientation.z, goal.pose.pose.orientation.w) = q
        for attempt in range(3):
            fut = self.nav.send_goal_async(goal)
            while not fut.done():
                self.sleep(0.05)
            gh = fut.result()
            if not gh.accepted:
                self.get_logger().warning("goal rejected, retrying")
                self.sleep(1.0)
                continue
            res = gh.get_result_async()
            t0 = self.now()
            heading, last_xy, centre = None, None, 0.0
            try:
                while not res.done():
                    if sweep_neck:
                        heading, last_xy, centre = self.travel_bearing(heading, last_xy, centre)
                        want = centre + 0.7 * math.sin(0.9 * (self.now() - t0))
                        want = max(-1.5, min(1.5, want))
                        neck = self.jpos["neck_joint"]
                        self.set_joint("neck_joint", neck + max(-0.08, min(0.08, want - neck)))
                    self.check_interrupt()
                    self.sleep(0.05)
            except Interrupted:
                gh.cancel_goal_async()
                self.stop()
                raise
            finally:
                if sweep_neck:
                    self.animate({"neck_joint": 0.0}, 0.6)
            status = res.result().status
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.uv_pub.publish(Bool(data=False))
                return True
            self.get_logger().warning(f"{label}: nav status {status}, clearing costmaps and retrying")
            self.clear_costmaps()
        self.uv_pub.publish(Bool(data=False))
        self.get_logger().error(f"{label}: navigation failed")
        return False

    def fine_move(self, p, vmax=0.12, wmax=0.6, tol=0.012, ytol=0.02, timeout=25.0):
        """Holonomic P-controller straight to a pose (docking / strafing). Nav2 must be idle."""
        t0 = self.now()
        self.sleep(1.1)  # let the velocity smoother time out so we own /cmd_vel
        while self.now() - t0 < timeout:
            x, y, _, yaw = self.pose()
            ex, ey, eyaw = p["x"] - x, p["y"] - y, wrap(p["yaw"] - yaw)
            if math.hypot(ex, ey) < tol and abs(eyaw) < ytol:
                break
            # world error -> body frame
            bx = math.cos(yaw) * ex + math.sin(yaw) * ey
            by = -math.sin(yaw) * ex + math.cos(yaw) * ey
            k = 1.2
            vx, vy = k * bx, k * by
            n = math.hypot(vx, vy)
            if n > vmax:
                vx, vy = vx * vmax / n, vy * vmax / n
            t = Twist()
            t.linear.x, t.linear.y = vx, vy
            t.angular.z = max(-wmax, min(wmax, 1.5 * eyaw))
            self.cmd_pub.publish(t)
            self.sleep(0.05)
        self.stop()

    def clear_costmaps(self):
        for c in self.clear_srvs:
            if c.service_is_ready():
                c.call_async(ClearEntireCostmap.Request())

    # ================================================================== joints
    def set_joint(self, j, v):
        with self.jlock:
            self.jpos[j] = v
        self.jpub[j].publish(Float64(data=float(v)))

    def animate(self, targets, duration):
        start = dict(self.jpos)
        t0 = self.now()
        while True:
            s = smoothstep((self.now() - t0) / max(duration, 1e-3))
            for j, v in targets.items():
                self.set_joint(j, start[j] + (v - start[j]) * s)
            if s >= 1.0:
                break
            self.sleep(0.02)

    def arm_to(self, q, duration):
        self.animate(dict(zip(ARM, q)), duration)

    def arm_line(self, p0, p1, duration, steps=40):
        """Straight-line TCP motion (gripper vertical) via IK at each step."""
        for k in range(1, steps + 1):
            s = smoothstep(k / steps)
            p = [a + (b - a) * s for a, b in zip(p0, p1)]
            q = arm_ik.ik_down(*p)
            for j, v in zip(ARM, q):
                self.set_joint(j, v)
            self.sleep(duration / steps)

    def gripper(self, opening, duration=0.6):
        self.animate({"finger_l_joint": opening, "finger_r_joint": opening}, duration)

    def tray(self, out):
        self.status["tray_locked"] = not out
        self.animate({"tray_joint": TRAY_OUT if out else 0.0}, 2.0)

    # ================================================================== stages
    def stage_boot(self):
        self.set_state("POST", "Power-on self test: motors, BMS 24.1 V 92%, LiDAR, RealSense, load cell")
        if not self.nav.wait_for_server(timeout_sec=60.0):
            raise RuntimeError("navigate_to_pose action server not available")
        while True:
            try:
                self.pose()
                break
            except Exception:
                self.get_logger().info("waiting for map->base_link (AMCL)...")
                self.sleep(1.0)
        self.animate({"arm_j1": arm_ik.STOW[0], "arm_j2": arm_ik.STOW[1], "arm_j3": arm_ik.STOW[2],
                      "arm_j4": arm_ik.STOW[3], "finger_l_joint": FINGER_OPEN,
                      "finger_r_joint": FINGER_OPEN}, 2.0)
        self.load_g = 0.0
        self.set_state("POST", "Load cell tared: 0.0 g | AMCL localised on hospital map")
        self.animate({"neck_joint": 0.9}, 0.8)
        self.animate({"neck_joint": -0.9}, 1.2)
        self.animate({"neck_joint": 0.0}, 0.8)
        self.say("Good morning. CHANSI is online.")
        self.sleep(1.0)

    def stage_pharmacy(self):
        o = self.sc["order"]
        self.set_state("TRANSIT", f"Order {o['id']}: collect {o['drug']} from pharmacy")
        self.goto(self.sc["pharmacy_approach"], "pharmacy")
        self.set_state("DOCKING", "Aligning with dispensing port")
        self.fine_move(self.sc["pharmacy_port"], vmax=0.08)
        self.set_state("PICK", "Robotic arm collecting medication from dispensing port")
        g = self.sc["station_grasp_base"]
        above = [g[0], g[1], g[2] + 0.06]
        self.arm_to(arm_ik.READY, 1.5)
        self.arm_to(arm_ik.ik_down(*above), 1.2)
        self.arm_line(above, g, 1.0)
        # dispenser presents the cup: spawn it between the fingers (DetachableJoint grabs it)
        # odom is the exact Gazebo world pose; map would add the AMCL error and miss the fingers
        tcp = self.tf.lookup_transform("odom", "gripper_tcp", Time(), timeout=Duration(seconds=0.5))
        cx, cy, cz = (tcp.transform.translation.x, tcp.transform.translation.y,
                      tcp.transform.translation.z + 0.010)
        self.gz("create", "gz.msgs.EntityFactory",
                f'sdf: "{CUP_SDF}" name: "med_cup" pose: {{position: {{x: {cx:.4f}, y: {cy:.4f}, z: {cz:.4f}}}}}')
        self.sleep(0.4)
        self.gripper(FINGER_CLOSED)
        lift = [g[0], g[1], g[2] + 0.07]
        self.arm_line(g, lift, 1.0)
        self.set_state("PICK", "Backing off to open the drawer")
        self.fine_move(self.sc["pharmacy_backoff"], vmax=0.08)
        self.tray(True)
        d = self.sc["drawer_place_base"]
        over = [d[0], d[1], d[2] + 0.07]
        self.arm_to(arm_ik.ik_down(*over), 1.5)
        self.arm_line(over, d, 1.0)
        self.gripper(FINGER_OPEN)
        self.cup_detach.publish(Empty())
        self.sleep(0.5)
        self.arm_line(d, over, 0.8)
        self.arm_to(arm_ik.READY, 1.0)
        self.arm_to(arm_ik.STOW, 1.5)
        # load cell settles
        for k in range(12):
            self.load_g = o["dose_weight_g"] * min(1.0, (k + 1) / 8.0)
            self.sleep(0.08)
        self.tray(False)
        self.clear_costmaps()
        self.set_state("SECURED", f"Payload {self.load_g:.1f} g verified, drawer LOCKED to {o['patient']}")
        self.sleep(1.0)

    def stage_handover(self):
        o = self.sc["order"]
        patient = next(p for p in self.sc["patients"] if p["id"] == o["patient"])
        self.set_state("TRANSIT", f"Delivering {o['drug']} to {patient['name']} ({patient['id']}), Ward B")
        self.goto(self.sc["ward_b_approach"], "ward B", sweep_neck=False)
        self.set_state("ALIGN", "Holonomic strafe to bedside (no rotation)")
        self.fine_move(self.sc["ward_b_bedside"], vmax=0.12)
        x, y, _, yaw = self.pose()
        neck = max(-1.5, min(1.5, wrap(math.atan2(patient["y"] - y, patient["x"] - x) - yaw)))
        self.animate({"neck_joint": neck}, 1.0)
        self.say(f"Hello {patient['name'].split()[-1]}, I have your medication. "
                 "Please tap your MedID wristband on my screen.")
        # -------- closed-loop MedID verification --------
        self.set_state("AUTH", "Waiting for MedID: RFID wristband + face match + payload check")
        self.scan_id = None
        t0 = self.now()
        while self.scan_id is None:
            if self.auto_auth and self.now() - t0 > 2.5:
                self.scan_id = o["patient"]
            if self.now() - t0 > 120:
                self.set_state("AUTH", "No MedID presented - returning", level="alarm")
                return False
            self.sleep(0.1)
        rfid_ok = self.scan_id == o["patient"]
        face_ok = o["patient"] in self.visible and self.visible[o["patient"]]["lock"] >= 1.0
        if not face_ok:  # give the rPPG/face pipeline a moment
            self.sleep(2.0)
            face_ok = o["patient"] in self.visible
        weight_ok = abs(self.load_g - o["dose_weight_g"]) <= o["dose_weight_g"] * o["tolerance"]
        verdict = (f"RFID {self.scan_id} {'OK' if rfid_ok else 'MISMATCH'} | "
                   f"Face {'OK' if face_ok else 'FAIL'} | Payload {self.load_g:.1f} g "
                   f"{'OK' if weight_ok else 'FAIL'}")
        if not (rfid_ok and face_ok and weight_ok):
            self.set_state("ACCESS DENIED", verdict, level="alarm")
            self.say("Identity could not be verified. The drawer stays locked. Alerting the nurse station.")
            self.alert_pub.publish(String(data=dumps({"type": "access_denied", "order": o["id"],
                                                       "scanned": self.scan_id})))
            self.sleep(3.0)
            self.status["level"] = "info"
            return False
        self.set_state("VERIFIED", verdict)
        self.say("Identity verified. Unlocking your medication.")
        self.tray(True)
        self.set_state("DISPENSE", "Drawer open - patient removing medication")
        self.sleep(2.0)
        self.gz("remove", "gz.msgs.Entity", 'name: "med_cup" type: MODEL')
        # load cell: correct handover removes the full cup; the injected fault removes only part of it
        removed = o["dose_weight_g"] * (0.65 if self.inject_error else 1.0)
        for k in range(10):
            self.load_g = o["dose_weight_g"] - removed * (k + 1) / 10
            self.sleep(0.08)
        dw = o["dose_weight_g"] - self.load_g
        ok = abs(dw - o["dose_weight_g"]) <= o["dose_weight_g"] * o["tolerance"]
        if ok:
            self.set_state("DELIVERED", f"dW = {dw:.1f} g matches prescribed {o['dose_weight_g']:.1f} g "
                                        f"-> logged to HIS")
            self.say("Delivery confirmed. Get well soon.")
        else:
            self.set_state("DOSAGE ERROR", f"dW = {dw:.1f} g != prescribed {o['dose_weight_g']:.1f} g "
                                           f"-> tray locked, nurse alerted", level="alarm")
            self.say("Dosage mismatch detected. Please wait, a nurse is on the way.")
            self.alert_pub.publish(String(data=dumps({"type": "dosage_error", "order": o["id"],
                                                       "delta_g": round(dw, 1)})))
        self.sleep(1.5)
        self.tray(False)
        self.status["level"] = "info"
        self.animate({"neck_joint": 0.0}, 0.8)
        return ok

    def stage_code_blue(self):
        p = self.critical
        self.handled_critical.add(p["id"])
        self.uv_pub.publish(Bool(data=False))
        self.set_state("CODE BLUE", f"PRIORITY INTERRUPT: {p['name']} HR {p['hr']:.0f} SpO2 {p['spo2']:.0f}% "
                                    f"- delivery task suspended", level="alarm",
                       alert={"x": p["x"], "y": p["y"], "id": p["id"]})
        self.animate({"beacon_joint": 0.06}, 0.4)
        self.alert_pub.publish(String(data=dumps({
            "type": "code_blue", "patient": p["id"], "hr": p["hr"], "spo2": p["spo2"],
            "location": {"x": p["x"], "y": p["y"], "zone": "Corridor, outside Ward B"},
            "paged": "on-call physician + nearest nurse station"})))
        self.say("Code blue. Medical emergency in the corridor. Please clear the way.")
        # position beside the patient as a beacon, camera on the patient
        _, y, _, _ = self.pose()
        side = -1.0 if y < p["y"] else 1.0          # approach from the side we are on
        stand = {"x": p["x"] - 0.4, "y": p["y"] + side * self.sc["code_blue_standoff"],
                 "yaw": -side * math.pi / 2}
        # Nav2 to a point in open corridor first (the robot may still be in a doorway), then dock in
        staging = {"x": stand["x"], "y": stand["y"] + side * 0.45, "yaw": stand["yaw"]}
        self.goto(staging, "code blue staging", uv=False)
        self.fine_move(stand, vmax=0.2, wmax=1.0, tol=0.03, ytol=0.05)
        self.set_state("CODE BLUE", "Beacon active, vitals streaming to responders. "
                                    "Waiting for staff acknowledgement", level="alarm",
                       alert={"x": p["x"], "y": p["y"], "id": p["id"]})
        t0 = self.now()
        while not self.flags["cb_ack"] and self.now() - t0 < 8.0:
            self.sleep(0.2)
        self.flags["cb_ack"] = False
        self.set_state("CODE BLUE", "Responders on scene - handing over", level="info",
                       alert={"x": p["x"], "y": p["y"], "id": p["id"]})
        self.say("Responders have arrived. Handing over.")
        self.sleep(2.0)
        self.animate({"beacon_joint": 0.0}, 0.6)
        self.status.pop("alert", None)

    def stage_evacuation(self):
        f = self.sc["fire"]
        self.uv_pub.publish(Bool(data=False))
        exits = self.sc["exits"]
        safe = {k: v for k, v in exits.items()
                if math.hypot(v["x"] - f["x"], v["y"] - f["y"]) > f["radius"] + 1.0}
        x, y, _, _ = self.pose()
        name, ex = min(safe.items(), key=lambda kv: math.hypot(kv[1]["x"] - x, kv[1]["y"] - y))
        self.animate({"beacon_joint": 0.06}, 0.4)
        self.set_state("EVACUATION", f"Fire alarm: east corridor. Exit B blocked -> routing to Exit {name}",
                       level="alarm")
        self.say(f"Fire alarm. Please stay calm and follow me to exit {name}.")
        j = self.sc["evac_junction"]
        self.goto(j, "evac junction", uv=False)
        self.status["evac"] = {"from": [j["x"], j["y"]], "to": [ex["x"], ex["y"]], "exit": name}
        self.set_state("EVACUATION", f"Guiding occupants to Exit {name}", level="alarm")
        self.say(f"This way to exit {name}. Please follow the green arrows.")
        lead = {"x": ex["x"] + 1.6, "y": 0.0, "yaw": math.pi}
        # lead at walking-assist pace, updating the arrows as we go
        t0 = self.now()
        while self.now() - t0 < 90:
            x, y, _, yaw = self.pose()
            self.status["evac"]["from"] = [x, y]
            if abs(lead["x"] - x) < 0.1:
                break
            t = Twist()
            vx_w = max(-0.3, min(0.3, 1.0 * (lead["x"] - x)))
            vy_w = max(-0.2, min(0.2, 1.0 * (lead["y"] - y)))
            t.linear.x = math.cos(yaw) * vx_w + math.sin(yaw) * vy_w
            t.linear.y = -math.sin(yaw) * vx_w + math.cos(yaw) * vy_w
            t.angular.z = max(-0.6, min(0.6, 1.5 * wrap(lead["yaw"] - yaw)))
            self.cmd_pub.publish(t)
            self.sleep(0.05)
        self.stop()
        self.say(f"Exit {name} reached. Please proceed to the assembly point.")
        self.set_state("EVACUATION", f"Occupants at Exit {name}. Reporting head-count to command",
                       level="info")
        self.sleep(3.0)
        self.status.pop("evac", None)
        self.animate({"beacon_joint": 0.0}, 0.6)

    def stage_dock(self):
        self.set_state("RETURN", "Returning to charging dock (UV-C sterilising the route)")
        self.goto(self.sc["dock_approach"], "dock approach")
        self.set_state("DOCKING", "Reversing onto charger")
        self.fine_move(self.sc["dock"], vmax=0.08)
        self.set_state("CHARGING", "Docked. Uploading interaction log to HIS.")
        self.say("Shift tasks complete. Charging.")

    # ================================================================== scenarios
    def run(self):
        self.sleep(self.start_delay)
        self.stage_boot()
        m = self.mode
        if m in ("full", "delivery"):
            self.stage_pharmacy()
            self.stage_handover()
        if m == "full":
            self.set_state("TRANSIT", "Next task: ICU vitals round (watching corridor with rPPG)")
            self.watch_vitals = True
            try:
                self.goto(self.sc["icu_approach"], "ICU", sweep_neck=True)
            except Interrupted:
                self.watch_vitals = False
                self.stage_code_blue()
            self.watch_vitals = False
            self.say("Fire alarm received from building management.")
            self.stage_evacuation()
        if m == "codeblue":
            self.watch_vitals = True
            try:
                self.goto(self.sc["icu_approach"], "corridor", sweep_neck=True)
                self.get_logger().warning("reached ICU without detecting the patient")
            except Interrupted:
                self.watch_vitals = False
                self.stage_code_blue()
        if m == "evacuation":
            self.stage_evacuation()
        self.stage_dock()
        self.set_state("IDLE", "Demo complete")


def main():
    rclpy.init()
    node = Mission()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    try:
        node.run()
        time.sleep(2.0)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        ex.shutdown()           # stop the spin thread before tearing the node down
        th.join(timeout=2.0)
        node.destroy_node()
        rclpy.try_shutdown()
