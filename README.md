# CHANSI — ROS 2 simulation

**Clinical Health Assistance Navigation & System Intelligence**: a simulation of the CHANSI hospital robot for the prototype video. It runs on ROS 2 Jazzy, Gazebo Harmonic and Nav2.

It shows the robot doing what the invention disclosure claims:

| Claim / feature | What you see in the sim |
|---|---|
| Holonomic mecanum base (claim 5) | Nav2 MPPI in `Omni` mode, plus a sideways strafe to line up with the bed without turning. The wheels spin with the correct mecanum kinematics. |
| Closed-loop MedID handover (claims 1, 6) | The drawer stays locked until three checks pass: RFID, face match and load-cell weight. Then it opens, and the robot checks the weight change (ΔW) against the prescribed dose. |
| Priority-interrupt Code Blue (claim 3) | The camera-based (rPPG) vitals model spots a collapsed visitor. The robot cancels the delivery, raises its beacon, pages the doctor and stands guard as a beacon. |
| Velocity-modulated UV-C (claim 4) | A UV dose heat-map is painted on the floor in RViz. A Nav2 speed limit makes sure the target dose is reached. |
| 4-DOF arm + drawer | The arm picks the medicine cup at the pharmacy port and drops it into the drawer. The cup is a real physics object. |
| Evacuation guidance | On a fire alarm the robot skips the blocked exit, picks the safe one, and shows animated green arrows as it leads people out. |
| Dual-tier safety, E-stop, first-aid kit, 180° neck, RPLIDAR A3, RealSense | All modelled on the 29×29×30 cm robot. |

## Packages

```
src/
  chansi_description/   URDF/xacro robot + Gazebo plugins (legacy SDF models kept in models/)
  chansi_gazebo/        hospital world + matching Nav2 map (tools/gen_hospital.py generates both)
  chansi_bringup/       sim / nav / demo launch files, ros_gz bridge, Nav2 params, RViz layout
  chansi_mission/       mission FSM, vitals sim, UV-C dose model, HUD, mecanum kinematics
```

## Install (Ubuntu 24.04)

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-ros-gz ros-jazzy-navigation2 \
  ros-jazzy-xacro ros-jazzy-joint-state-publisher-gui ros-jazzy-teleop-twist-keyboard
# optional voice lines for the video:
sudo apt install espeak-ng

cd <this repo>
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## Run

```bash
ros2 launch chansi_bringup demo.launch.py                       # full story (~6-8 min)
ros2 launch chansi_bringup demo.launch.py scenario:=delivery    # pharmacy -> MedID handover -> dock
ros2 launch chansi_bringup demo.launch.py scenario:=codeblue
ros2 launch chansi_bringup demo.launch.py scenario:=evacuation
ros2 launch chansi_bringup demo.launch.py inject_dose_error:=true   # load-cell mismatch alarm
ros2 launch chansi_bringup demo.launch.py tts:=true                 # robot speaks its lines
ros2 launch chansi_bringup demo.launch.py mission:=false            # sim + Nav2 only (RViz goals / teleop)
ros2 launch chansi_description display.launch.py                    # inspect the model with joint sliders
```

Things you can trigger live while it runs:

```bash
# manual MedID tap (start with auto_auth:=false)
ros2 topic pub --once /chansi/medid/scan std_msgs/String "data: MRN-2047"   # correct patient
ros2 topic pub --once /chansi/medid/scan std_msgs/String "data: MRN-2048"   # wrong patient -> ACCESS DENIED
ros2 topic pub --once /chansi/code_blue/ack std_msgs/Empty                    # responders arrived
ros2 topic echo /chansi/alert                                                 # what the hospital receives
ros2 run teleop_twist_keyboard teleop_twist_keyboard                          # Shift+keys = strafe
```

## Shooting the video

The full scenario plays in this order, one beat per shot:

1. **Boot at the dock.** POST, load-cell tare, the head scans left and right, and the robot greets.
2. **Transit to the pharmacy.** The UV-C trail appears in RViz, and the speed cap shows in the HUD.
3. **Pharmacy pick.** The robot docks to the port, and the arm picks the cup and drops it into the drawer. The drawer locks, and the load cell reads 48.0 g.
4. **Ward B.** The robot drives to the bed, strafes sideways to the bedside, and turns its head to the patient. The MedID triple check runs, the drawer unlocks, and ΔW is verified and logged.
5. **On the way to the ICU.** The head sweeps and the camera's view cone is drawn. The collapsed visitor is detected, and **CODE BLUE** starts: beacon up, red pulsing ring, page sent, robot stands guard.
6. **Fire alarm.** Exit B is blocked by fire. The robot goes to the junction and leads people west with flowing green arrows.
7. **Return to the dock** and start charging.

How to film it:
- **Gazebo:** right-click `chansi` in the Entity Tree and choose **Follow** for a chase camera. Use the plugin menu ⋮ → **Video Recorder** to record straight to mp4.
- **RViz:** the layout opens on a top-down hospital view. In the Views panel, switch to the saved **Follow CHANSI** view for a third-person shot. The RealSense feed is docked as an image panel.
- **Recording RViz on a Wayland desktop:** `ros2 launch chansi_bringup demo.launch.py rviz_isolated:=true` opens RViz in its own 1920x1080 window without black flashes (other sizes: `rviz_size:=WxH`).
- For an editor-friendly result, screen-record Gazebo and RViz side by side (e.g. with OBS), or record each one separately and cut between them.
- `scenario:=` runs each beat on its own, so you can retake a single shot without replaying the whole story.

## What is simulated vs. real

- **Base motion** uses Gazebo's `VelocityControl` (true holonomic motion) instead of roller contact physics, which is unreliable in Gazebo. The wheels are spun to match.
- **Vitals** (rPPG heart rate, SpO₂, thermal temperature) are synthetic per patient. They only show up when a face is inside the camera's view cone, within range, with a clear line of sight, and after a 1.5 s lock-on.
- **RFID and face match** are simulated. Face match passes only if the camera currently sees the patient.
- **The load cell** is a modelled reading, not a force sensor.
- **UV-C dose** is computed from odometry: dose = I·L/v. The floor glow is a spot light on the robot.
- **Thermal camera** is not simulated; its value comes from the vitals model.

## Editing the hospital

Edit `src/chansi_gazebo/tools/gen_hospital.py`, then run:

```bash
python3 src/chansi_gazebo/tools/gen_hospital.py
```

This regenerates `worlds/hospital.sdf` **and** `maps/hospital.pgm/.yaml`, so the map always matches the world. If you move things, update the poses in `src/chansi_mission/config/scenario.yaml`.

`worlds/chansi_hospital.sdf` and `models/chansi/*.sdf` are the original hand-written files. The launch files don't use them.
