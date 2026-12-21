#!/usr/bin/env python3
"""Generate the CHANSI hospital world (SDF) and the matching Nav2 occupancy map.

One layout -> two outputs, so the map can never drift from the world:
  worlds/hospital.sdf
  maps/hospital.pgm + maps/hospital.yaml

Run from anywhere:  python3 gen_hospital.py
Coordinates: metres, world frame == map frame. Building spans x[-15,15], y[-8,8].
Central corridor y[-1.5,1.5] runs east-west with exits at both ends.
"""
import math
import os
import struct

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)

WALL_T = 0.2
WALL_H = 2.6
CORR = 1.5          # corridor half-width
DOOR = 1.7          # door width
XMIN, XMAX, YMIN, YMAX = -15.0, 15.0, -8.0, 8.0
EXIT_HALF = 1.3     # exit opening half-width at corridor ends

# colours (r g b)
C_WALL = (0.93, 0.92, 0.89)
C_WALL_ACCENT = (0.91, 0.66, 0.72)   # CHANSI pink skirting
C_CORR_FLOOR = (0.78, 0.80, 0.82)
C_BED = (0.85, 0.86, 0.88)
C_MATTRESS = (0.55, 0.75, 0.88)
C_PILLOW = (0.97, 0.97, 0.97)
C_WOOD = (0.62, 0.48, 0.34)
C_SHELF = (0.80, 0.83, 0.86)
C_DARK = (0.15, 0.15, 0.17)
C_SKIN = (0.87, 0.70, 0.58)
C_GOWN = (0.55, 0.78, 0.80)
C_SCRUB = (0.25, 0.55, 0.60)
C_GREEN = (0.20, 0.75, 0.35)
C_RED = (0.85, 0.15, 0.15)

ROOM_FLOORS = {  # name: (x0, x1, y0, y1, colour)
    "pharmacy":  (-15.0, -7.5, CORR, YMAX, (0.80, 0.88, 0.96)),
    "ward_a":    (-7.5, 0.0, CORR, YMAX, (0.92, 0.88, 0.80)),
    "ward_b":    (0.0, 7.5, CORR, YMAX, (0.92, 0.88, 0.80)),
    "icu":       (7.5, 15.0, CORR, YMAX, (0.86, 0.94, 0.86)),
    "charging":  (-15.0, -7.5, YMIN, -CORR, (0.88, 0.86, 0.92)),
    "nurse":     (-7.5, 0.0, YMIN, -CORR, (0.95, 0.90, 0.90)),
    "ward_c":    (0.0, 7.5, YMIN, -CORR, (0.92, 0.88, 0.80)),
    "isolation": (7.5, 15.0, YMIN, -CORR, (0.96, 0.92, 0.80)),
}


class World:
    def __init__(self):
        self.models = []      # SDF snippets
        self.obstacles = []   # (cx, cy, sx, sy, yaw) footprints that go into the static map
        self.n = 0

    def _name(self, base):
        self.n += 1
        return f"{base}_{self.n}"

    def box(self, name, x, y, z, sx, sy, sz, color, yaw=0.0, collide=True,
            in_map=True, emissive=None):
        """Static box. z is the box centre height."""
        name = self._name(name)
        em = ""
        if emissive:
            em = f"<emissive>{emissive[0]} {emissive[1]} {emissive[2]} 1</emissive>"
        col = ""
        if collide:
            col = (f"<collision name='c'><geometry><box><size>{sx} {sy} {sz}</size>"
                   f"</box></geometry></collision>")
        self.models.append(
            f"""  <model name='{name}'><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>
    <link name='l'>{col}
      <visual name='v'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>
        <material><ambient>{color[0]} {color[1]} {color[2]} 1</ambient><diffuse>{color[0]} {color[1]} {color[2]} 1</diffuse><specular>0.1 0.1 0.1 1</specular>{em}</material></visual>
    </link></model>""")
        # only things the 2D lidar (~0.33 m) can see go in the map
        if collide and in_map and (z - sz / 2.0) < 0.40:
            self.obstacles.append((x, y, sx, sy, yaw))

    def cyl(self, name, x, y, z, r, h, color, collide=True, in_map=True):
        name = self._name(name)
        col = ""
        if collide:
            col = (f"<collision name='c'><geometry><cylinder><radius>{r}</radius><length>{h}</length>"
                   f"</cylinder></geometry></collision>")
        self.models.append(
            f"""  <model name='{name}'><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose>
    <link name='l'>{col}
      <visual name='v'><geometry><cylinder><radius>{r}</radius><length>{h}</length></cylinder></geometry>
        <material><ambient>{color[0]} {color[1]} {color[2]} 1</ambient><diffuse>{color[0]} {color[1]} {color[2]} 1</diffuse></material></visual>
    </link></model>""")
        if collide and in_map and (z - h / 2.0) < 0.40:
            self.obstacles.append((x, y, 2 * r, 2 * r, 0.0))

    def raw(self, sdf):
        self.models.append(sdf)

    # ---- composite props -------------------------------------------------
    def wall(self, x0, y0, x1, y1):
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        length = math.hypot(x1 - x0, y1 - y0)
        yaw = math.atan2(y1 - y0, x1 - x0)
        self.box("wall", cx, cy, WALL_H / 2, length + WALL_T, WALL_T, WALL_H, C_WALL, yaw)
        # pink skirting strip, visual only
        self.box("skirt", cx, cy, 0.08, length + WALL_T + 0.002, WALL_T + 0.02, 0.16,
                 C_WALL_ACCENT, yaw, collide=False)

    def wall_with_doors(self, y, door_xs, x0=XMIN, x1=XMAX):
        """Horizontal wall at y from x0..x1 with door gaps centred at door_xs."""
        xs = [x0]
        for d in sorted(door_xs):
            xs += [d - DOOR / 2, d + DOOR / 2]
        xs.append(x1)
        for i in range(0, len(xs), 2):
            if xs[i + 1] - xs[i] > 0.05:
                self.wall(xs[i], y, xs[i + 1], y)

    def bed(self, x, y, head_dir, patient=True, gown=C_GOWN):
        """Hospital bed 2.0 x 0.95. head_dir: +1 head toward +y, -1 toward -y."""
        yaw = 0.0
        self.box("bed_base", x, y, 0.28, 0.95, 2.0, 0.56, C_BED)
        self.box("mattress", x, y, 0.62, 0.92, 1.95, 0.12, C_MATTRESS, collide=False)
        hy = y + head_dir * 0.80
        self.box("pillow", x, hy, 0.72, 0.6, 0.30, 0.10, C_PILLOW, collide=False)
        self.box("headboard", x, y + head_dir * 1.02, 0.55, 0.98, 0.05, 1.1, C_WOOD, in_map=False)
        if patient:
            # lying patient: head, torso, legs under a blanket
            self.cyl("p_head", x, hy, 0.82, 0.10, 0.18, C_SKIN, collide=False)
            self.box("p_body", x, y + head_dir * 0.15, 0.76, 0.48, 1.05, 0.16, gown, collide=False)
        return yaw

    def bedside(self, x, y):
        self.box("bedside_table", x, y, 0.33, 0.45, 0.45, 0.66, C_WOOD)
        self.cyl("water_cup", x + 0.08, y, 0.72, 0.035, 0.11, (0.7, 0.85, 1.0), collide=False)

    def iv_pole(self, x, y):
        self.cyl("iv_pole", x, y, 0.9, 0.015, 1.8, (0.75, 0.75, 0.78))
        self.cyl("iv_base", x, y, 0.03, 0.22, 0.06, (0.3, 0.3, 0.32))
        self.box("iv_bag", x, y, 1.65, 0.12, 0.04, 0.22, (0.85, 0.95, 1.0), collide=False)

    def plant(self, x, y):
        self.cyl("pot", x, y, 0.22, 0.2, 0.44, (0.55, 0.35, 0.25))
        self.cyl("leaves", x, y, 0.75, 0.32, 0.65, (0.25, 0.55, 0.25), collide=False)

    def chair(self, x, y, yaw=0.0, color=(0.30, 0.45, 0.70)):
        self.box("chair_seat", x, y, 0.23, 0.48, 0.48, 0.46, color, yaw)
        dx, dy = -0.22 * math.cos(yaw), -0.22 * math.sin(yaw)
        self.box("chair_back", x + dx, y + dy, 0.7, 0.06 if abs(math.cos(yaw)) > 0.5 else 0.48,
                 0.48 if abs(math.cos(yaw)) > 0.5 else 0.06, 0.5, color, in_map=False)

    def monitor_cart(self, x, y):
        self.box("monitor_cart", x, y, 0.45, 0.5, 0.45, 0.9, (0.85, 0.85, 0.88))
        self.box("monitor_screen", x, y, 1.12, 0.42, 0.06, 0.32, C_DARK, collide=False,
                 emissive=(0.0, 0.25, 0.1))


def build():
    w = World()
    doors = [-11.25, -3.75, 3.75, 11.25]

    # ---------------- shell ----------------
    w.wall(XMIN, YMAX, XMAX, YMAX)                       # north outer
    w.wall(XMIN, YMIN, XMAX, YMIN)                       # south outer
    w.wall(XMIN, CORR + 0.0, XMIN, YMAX)                 # west outer, north part
    w.wall(XMIN, YMIN, XMIN, -CORR)                      # west outer, south part
    w.wall(XMAX, CORR, XMAX, YMAX)
    w.wall(XMAX, YMIN, XMAX, -CORR)
    w.wall_with_doors(CORR, doors)                       # corridor north wall
    w.wall_with_doors(-CORR, doors)                      # corridor south wall
    for x in (-7.5, 0.0, 7.5):                           # room dividers
        w.wall(x, CORR, x, YMAX)
        w.wall(x, YMIN, x, -CORR)

    # exit frames (green) at both corridor ends, visual only
    for ex, label in ((XMIN, "exit_a"), (XMAX, "exit_b")):
        w.box(label + "_sign", ex, 0.0, 2.35, 0.15, 2.0, 0.3, C_GREEN, collide=False,
              emissive=(0.1, 0.6, 0.2))
    # door headers above every door (visual only, makes doors read as doors)
    for d in doors:
        for y in (CORR, -CORR):
            w.box("door_header", d, y, 2.35, DOOR, WALL_T, 0.5, C_WALL, collide=False)

    # ---------------- floors (visual) ----------------
    w.box("corridor_floor", 0.0, 0.0, 0.001, XMAX - XMIN, 2 * CORR, 0.002, C_CORR_FLOOR,
          collide=False)
    # guidance stripe down the corridor
    w.box("corridor_stripe", 0.0, 0.0, 0.003, XMAX - XMIN, 0.08, 0.002, C_WALL_ACCENT,
          collide=False)
    for name, (x0, x1, y0, y1, c) in ROOM_FLOORS.items():
        w.box(name + "_floor", (x0 + x1) / 2, (y0 + y1) / 2, 0.001, x1 - x0, y1 - y0, 0.002, c,
              collide=False)

    # ---------------- pharmacy (NW) ----------------
    for x in (-13.6, -11.25, -8.9):
        w.box("pharm_shelf", x, 7.55, 0.95, 1.8, 0.5, 1.9, C_SHELF)
        for k, z in enumerate((0.5, 0.95, 1.4)):
            w.box("med_boxes", x, 7.42, z + 0.1, 1.6, 0.25, 0.18,
                  [(0.9, 0.5, 0.5), (0.5, 0.7, 0.9), (0.95, 0.85, 0.5)][k], collide=False)
    # low dispensing station the robot docks to. Its top (0.21) must stay below the cup at the grasp
    # point (scenario.yaml station_grasp_base), or the cup spawns inside it and jams the arm.
    w.box("dispense_station", -11.25, 5.0, 0.105, 0.9, 0.5, 0.21, (0.95, 0.95, 0.97))
    w.box("dispense_slot", -11.25, 4.76, 0.215, 0.5, 0.04, 0.02, C_WALL_ACCENT, collide=False,
          emissive=(0.5, 0.2, 0.3))
    w.box("pharm_counter", -14.3, 4.0, 0.5, 0.6, 2.4, 1.0, C_WOOD)

    # ---------------- ward A (N) ----------------
    for x in (-5.6, -1.9):
        w.bed(x, 6.85, +1)
        w.bedside(x - 0.85, 7.45)
        w.iv_pole(x + 0.7, 7.6)
    w.chair(-3.75, 3.2, 0.0)

    # ---------------- ward B (N) - target patient bed 1 at x=1.9 ----------------
    for i, x in enumerate((1.9, 5.6)):
        w.bed(x, 6.85, +1, gown=(0.85, 0.65, 0.80) if i == 0 else C_GOWN)
        w.bedside(x - 0.85, 7.45)
        w.iv_pole(x - 0.75, 6.4)
    w.chair(6.8, 3.0, math.pi / 2)

    # ---------------- ICU (NE) ----------------
    w.bed(11.25, 6.85, +1)
    w.monitor_cart(12.35, 7.3)
    w.box("ventilator", 10.1, 7.4, 0.55, 0.5, 0.5, 1.1, (0.9, 0.9, 0.95))
    w.iv_pole(10.2, 6.2)

    # ---------------- charging / utility (SW) ----------------
    w.box("dock_plate", -11.25, -7.75, 0.15, 0.8, 0.25, 0.30, (0.25, 0.25, 0.30))
    w.box("dock_led", -11.25, -7.62, 0.27, 0.3, 0.01, 0.04, (0.2, 0.9, 1.0), collide=False,
          emissive=(0.1, 0.6, 0.8))
    w.box("dock_pad", -11.25, -7.0, 0.004, 0.9, 1.2, 0.004, (0.35, 0.35, 0.45), collide=False)
    w.box("linen_cart", -13.9, -4.0, 0.5, 0.7, 1.2, 1.0, (0.7, 0.75, 0.85))
    w.box("supply_rack", -8.4, -7.5, 0.9, 1.6, 0.5, 1.8, C_SHELF)

    # ---------------- nurse station (S) ----------------
    w.box("nurse_desk", -3.75, -2.6, 0.55, 3.2, 0.7, 1.1, C_WOOD)
    w.box("nurse_desk_side", -5.55, -3.6, 0.55, 0.7, 2.0, 1.1, C_WOOD)
    w.box("nurse_monitor", -3.2, -2.7, 1.25, 0.5, 0.05, 0.3, C_DARK, collide=False,
          emissive=(0.0, 0.2, 0.3))
    w.chair(-3.75, -3.6, math.pi / 2, (0.25, 0.25, 0.3))
    w.chair(-2.4, -3.6, math.pi / 2, (0.25, 0.25, 0.3))
    w.box("med_fridge", -1.0, -7.5, 0.9, 0.8, 0.6, 1.8, (0.95, 0.95, 0.97))

    # ---------------- ward C (S) ----------------
    for x in (1.9, 5.6):
        w.bed(x, -6.85, -1)
        w.bedside(x - 0.85, -7.45)

    # ---------------- isolation (SE) ----------------
    w.bed(11.25, -6.85, -1, gown=(0.95, 0.85, 0.55))
    w.box("isolation_screen", 11.25, -4.2, 1.1, 3.2, 0.05, 2.2, (0.85, 0.92, 0.95))
    w.monitor_cart(12.4, -7.3)

    # ---------------- corridor dressing ----------------
    for x in (-13.0, 13.0):
        w.plant(x, 1.15)
    w.box("bench", -8.5, -1.22, 0.23, 1.6, 0.45, 0.46, (0.55, 0.40, 0.45))
    for x in (-7.0, 1.0, 9.0):
        w.box("sanitizer", x, 1.43, 1.2, 0.12, 0.10, 0.25, (0.9, 0.9, 0.95), collide=False)
    # parked wheelchair (approximate)
    w.box("wheelchair", -1.2, -1.15, 0.30, 0.6, 0.55, 0.6, (0.2, 0.2, 0.25))
    return w


DYNAMIC = """
  <!-- ===== Scenario props: NOT in the static map (seen live by LiDAR/camera) ===== -->

  <!-- Collapsed patient in the corridor (Code Blue scenario). Lies along the north wall. -->
  <model name='collapsed_patient'><static>true</static><pose>6.2 0.95 0 0 0 0</pose>
    <link name='l'>
      <collision name='c'><pose>0 0 0.17 0 0 0</pose><geometry><box><size>1.7 0.45 0.34</size></box></geometry></collision>
      <visual name='torso'><pose>0 0 0.14 0 0 0</pose><geometry><box><size>0.75 0.38 0.24</size></box></geometry>
        <material><ambient>0.35 0.45 0.65 1</ambient><diffuse>0.35 0.45 0.65 1</diffuse></material></visual>
      <visual name='head'><pose>0.52 0 0.11 0 0 0</pose><geometry><sphere><radius>0.11</radius></sphere></geometry>
        <material><ambient>0.87 0.70 0.58 1</ambient><diffuse>0.87 0.70 0.58 1</diffuse></material></visual>
      <visual name='legs'><pose>-0.62 0.02 0.08 0 0 0.1</pose><geometry><box><size>0.85 0.3 0.15</size></box></geometry>
        <material><ambient>0.2 0.2 0.25 1</ambient><diffuse>0.2 0.2 0.25 1</diffuse></material></visual>
      <visual name='knee'><pose>-0.45 0.05 0.22 0 0.6 0</pose><geometry><box><size>0.35 0.14 0.14</size></box></geometry>
        <material><ambient>0.2 0.2 0.25 1</ambient><diffuse>0.2 0.2 0.25 1</diffuse></material></visual>
    </link></model>

  <!-- Fire source for the evacuation scenario (east end of corridor). Visual only. -->
  <model name='fire_zone'><static>true</static><pose>12.5 -0.4 0 0 0 0</pose>
    <link name='l'>
      <visual name='glow'><pose>0 0 0.01 0 0 0</pose><geometry><cylinder><radius>0.9</radius><length>0.01</length></cylinder></geometry>
        <material><ambient>1 0.35 0 1</ambient><diffuse>1 0.35 0 1</diffuse><emissive>0.9 0.25 0 1</emissive></material></visual>
      <visual name='smoke'><pose>0 0 0.9 0 0 0</pose><geometry><sphere><radius>0.7</radius></sphere></geometry>
        <transparency>0.55</transparency>
        <material><ambient>0.3 0.3 0.3 1</ambient><diffuse>0.3 0.3 0.3 1</diffuse></material></visual>
      <light name='fire_light' type='point'><pose>0 0 0.5 0 0 0</pose>
        <diffuse>1 0.4 0.1 1</diffuse><specular>0.2 0.1 0 1</specular>
        <attenuation><range>6</range><constant>0.3</constant><linear>0.2</linear><quadratic>0.05</quadratic></attenuation>
        <cast_shadows>false</cast_shadows></light>
    </link></model>

  <!-- Staff member walking the corridor (dynamic obstacle). Mesh is fetched from Gazebo Fuel on
       first run; if offline the actor is simply invisible and the demo still works. -->
  <actor name='staff_walker'>
    <skin><filename>https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae</filename><scale>1.0</scale></skin>
    <animation name='walking'>
      <filename>https://fuel.gazebosim.org/1.0/Mingfei/models/actor/tip/files/meshes/walk.dae</filename>
      <interpolate_x>true</interpolate_x>
    </animation>
    <script><loop>true</loop><delay_start>0</delay_start><auto_start>true</auto_start>
      <trajectory id='0' type='walking'>
        <waypoint><time>0</time><pose>-12 -0.75 1.0 0 0 0</pose></waypoint>
        <waypoint><time>22</time><pose>4 -0.75 1.0 0 0 0</pose></waypoint>
        <waypoint><time>23.5</time><pose>4 -0.75 1.0 0 0 3.1416</pose></waypoint>
        <waypoint><time>45.5</time><pose>-12 -0.75 1.0 0 0 3.1416</pose></waypoint>
        <waypoint><time>47</time><pose>-12 -0.75 1.0 0 0 0</pose></waypoint>
      </trajectory>
    </script>
  </actor>
"""


def world_sdf(w):
    head = """<?xml version='1.0'?>
<!-- AUTO-GENERATED by chansi_gazebo/tools/gen_hospital.py - edit the script, not this file. -->
<sdf version='1.9'>
<world name='hospital'>
  <physics name='1ms' type='ignored'><max_step_size>0.002</max_step_size><real_time_factor>1.0</real_time_factor></physics>
  <plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'/>
  <plugin filename='gz-sim-user-commands-system' name='gz::sim::systems::UserCommands'/>
  <plugin filename='gz-sim-scene-broadcaster-system' name='gz::sim::systems::SceneBroadcaster'/>
  <plugin filename='gz-sim-sensors-system' name='gz::sim::systems::Sensors'><render_engine>ogre2</render_engine></plugin>
  <plugin filename='gz-sim-imu-system' name='gz::sim::systems::Imu'/>

  <scene><ambient>0.55 0.55 0.58 1</ambient><background>0.82 0.88 0.95 1</background><shadows>true</shadows><grid>false</grid></scene>

  <light type='directional' name='sun'>
    <cast_shadows>true</cast_shadows><pose>0 0 20 0 0 0</pose>
    <diffuse>0.85 0.85 0.82 1</diffuse><specular>0.2 0.2 0.2 1</specular>
    <direction>-0.3 0.2 -0.9</direction>
  </light>
"""
    # ceiling-ish panel lights over each room for nicer renders (no shadows = cheap)
    lights = []
    for name, (x0, x1, y0, y1, _) in ROOM_FLOORS.items():
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        lights.append(f"""  <light type='point' name='lamp_{name}'><pose>{cx} {cy} 2.4 0 0 0</pose>
    <diffuse>0.45 0.45 0.43 1</diffuse><specular>0.05 0.05 0.05 1</specular>
    <attenuation><range>9</range><constant>0.6</constant><linear>0.05</linear><quadratic>0.01</quadratic></attenuation>
    <cast_shadows>false</cast_shadows></light>""")
    ground = f"""  <model name='ground'><static>true</static>
    <link name='l'>
      <collision name='c'><geometry><plane><normal>0 0 1</normal><size>60 40</size></plane></geometry>
        <surface><friction><ode><mu>0.6</mu><mu2>0.6</mu2></ode></friction></surface></collision>
      <visual name='v'><geometry><plane><normal>0 0 1</normal><size>60 40</size></plane></geometry>
        <material><ambient>0.6 0.62 0.6 1</ambient><diffuse>0.6 0.62 0.6 1</diffuse></material></visual>
    </link></model>"""
    return "\n".join([head] + lights + [ground] + w.models + [DYNAMIC, "</world>\n</sdf>\n"])


def write_map(w, res=0.05, margin=1.0):
    x0, x1 = XMIN - margin, XMAX + margin
    y0, y1 = YMIN - margin, YMAX + margin
    W = int(round((x1 - x0) / res))
    H = int(round((y1 - y0) / res))
    FREE, OCC, UNK = 254, 0, 205
    half = res * 0.5 - 1e-6     # a cell that only touches an edge is not occupied (keeps walls symmetric)
    grid = bytearray([UNK]) * (W * H)
    # inside the building is free
    for j in range(H):
        y = y0 + (j + 0.5) * res
        for i in range(W):
            x = x0 + (i + 0.5) * res
            inside = XMIN < x < XMAX and YMIN < y < YMAX
            # exits lead to a short free apron so the planner can reach the exit line
            apron = (XMIN - 0.8 < x < XMAX + 0.8) and abs(y) < EXIT_HALF
            if inside or apron:
                grid[j * W + i] = FREE
    for (cx, cy, sx, sy, yaw) in w.obstacles:
        c, s = math.cos(yaw), math.sin(yaw)
        hx, hy = sx / 2, sy / 2
        ext = abs(c) * hx + abs(s) * hy, abs(s) * hx + abs(c) * hy
        i0 = max(0, int((cx - ext[0] - x0) / res) - 1); i1 = min(W - 1, int((cx + ext[0] - x0) / res))
        j0 = max(0, int((cy - ext[1] - y0) / res) - 1); j1 = min(H - 1, int((cy + ext[1] - y0) / res))
        for j in range(j0, j1 + 1):
            y = y0 + (j + 0.5) * res - cy
            for i in range(i0, i1 + 1):
                x = x0 + (i + 0.5) * res - cx
                lx, ly = c * x + s * y, -s * x + c * y
                if abs(lx) <= hx + half and abs(ly) <= hy + half:
                    grid[j * W + i] = OCC
    # PGM rows go top (max y) to bottom
    rows = [bytes(grid[j * W:(j + 1) * W]) for j in range(H - 1, -1, -1)]
    os.makedirs(os.path.join(PKG, "maps"), exist_ok=True)
    with open(os.path.join(PKG, "maps", "hospital.pgm"), "wb") as f:
        f.write(f"P5\n# CHANSI hospital map, generated\n{W} {H}\n255\n".encode())
        f.write(b"".join(rows))
    with open(os.path.join(PKG, "maps", "hospital.yaml"), "w") as f:
        f.write(f"image: hospital.pgm\nmode: trinary\nresolution: {res}\n"
                f"origin: [{x0}, {y0}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")
    return W, H


if __name__ == "__main__":
    w = build()
    os.makedirs(os.path.join(PKG, "worlds"), exist_ok=True)
    with open(os.path.join(PKG, "worlds", "hospital.sdf"), "w") as f:
        f.write(world_sdf(w))
    W, H = write_map(w)
    print(f"world: {len(w.models)} models | map {W}x{H} @0.05m | {len(w.obstacles)} static obstacles")
