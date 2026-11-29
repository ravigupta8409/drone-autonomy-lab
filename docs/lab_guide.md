# Drone lab, part 2: flight code, mapping, GPS-denied flight, companion computer

This picks up where `Drone_Development_Lab_Guide.docx` stops. You do every step yourself. All the
code is ready in `~/drone/Docs/next_steps/kit/`, and each step says where to copy it.

| Phase | What you build | Time |
|---|---|---|
| 0 | Folders, a `px4ws` helper, one Python gotcha | 15 min |
| 1 | Circle flights from your own code on both autopilots, plus the MAVROS square | 2–3 h |
| 2 | Map a textured yard with a depth camera (RTAB-Map), then fly with **GPS off** using visual odometry, and measure the error | 1–2 days |
| 3 | Move the ROS 2 side onto a "companion computer" (Docker container with its own IP) and test what happens when it fails | half a day |

**What is already checked.** I built the ROS 2 package, test-ran the VIO bridge with a fake
message, loaded the new world headless (camera topics, depth values and the camera TF are all
correct), and ran the error-analysis script on your old PX4 logs. **Nothing has been flown yet.**
The first flight of each phase is yours, so expect to tune a value or two.

**Kit contents**
```
kit/scripts/ap_circle.py            ArduPilot circle with acceleration feed-forward (pymavlink)
kit/scripts/ate_from_ulog.py        PX4 estimate vs simulator ground truth, from a .ulg log
kit/drone_offboard/                 ROS 2 package (goes into ~/drone/ros2_px4_ws/src)
    src/circle_offboard.cpp         PX4 offboard circle node (C++)
    scripts/vio_to_px4.py           RTAB-Map odometry -> PX4 EKF2 (GPS-denied flight)
    launch/camera_bridge.launch.py  Gazebo camera -> ROS 2, plus camera TF
    launch/companion.launch.py      everything the companion runs
    config/rgbd_bridge.yaml         Gazebo <-> ROS 2 topic map
kit/sim/                            goes into ~/drone/sim
    make_mapping_yard.py            generates the textured world
    models/x500_rgbd/               x500 with an aligned RGB-D camera
    start_yard.sh                   starts Gazebo with PX4's setup + the yard
kit/companion/                      goes into ~/drone/companion (Dockerfile, compose, deploy)
```

**Terminal convention.** T1, T2, … are separate terminal tabs. Every terminal is a *plain*
terminal unless the step says to type `ap` first. As before, never build or run PX4 in an
`ap` terminal.

---

## Phase 0 — Housekeeping

### 0.1 Folders
```bash
mkdir -p ~/drone/scripts ~/drone/sim ~/drone/maps ~/drone/companion
cp ~/drone/Docs/ap_square_pymavlink.py ~/drone/Docs/square_mission_mavros.py ~/drone/scripts/
cp ~/drone/Docs/next_steps/kit/scripts/*.py ~/drone/scripts/
chmod +x ~/drone/scripts/*.py
```
The two older scripts stay in `Docs` too, because they're the source for the .docx appendices.

### 0.2 A `px4ws` helper (like `ap`)
`~/.bashrc` doesn't source the PX4 ROS 2 workspace, so in a fresh terminal `px4_msgs` isn't
found and `MicroXRCEAgent` isn't on PATH. Add a helper:
```bash
cat >> ~/.bashrc <<'EOF'

# PX4 ROS 2 workspace: px4_msgs, MicroXRCEAgent, drone_offboard
px4ws() { source ~/drone/ros2_px4_ws/install/setup.bash; }
EOF
source ~/.bashrc
```
From now on, type `px4ws` in any terminal that runs the agent or a PX4 ROS 2 node.

### 0.3 Know this: OpenCV in Python is broken by a pip NumPy
PX4's setup pip-installed NumPy 2.5 into `~/.local`, but Ubuntu's OpenCV (`cv2`) was built for
NumPy 1.x, so `python3 -c "import cv2"` fails. Don't uninstall it: matplotlib and pandas in
`~/.local` need it. When a Python node needs `cv2` or `cv_bridge`, start it with
`PYTHONNOUSERSITE=1` in front, which makes Python use Ubuntu's NumPy 1.26:
```bash
PYTHONNOUSERSITE=1 python3 -c "import cv2; print(cv2.__version__)"
```
Nothing in this guide needs `cv2`. RTAB-Map is C++, and plain ROS 2 messages work with either NumPy.

### 0.4 Keep Gazebo's messaging on loopback (`GZ_IP`)
Without `GZ_IP`, gz-transport picks a network interface by itself. On this laptop it picked
`172.18.0.1`, a Docker bridge network. On 2026-11-27, during 2E, the connections over it dropped
mid-session, while the Ethernet link was also going down and up repeatedly:
- PX4's simulated clock froze, so PX4 stopped publishing.
- The ROS bridge went silent (`/clock`, `/camera/*` and `/imu` had no messages), so RTAB-Map
  stopped and `vio_to_px4.py` reported `sent 0.0 Hz`.

Gazebo itself kept running, and only the long-running connections died. Pin it to loopback:
```bash
echo 'export GZ_IP=127.0.0.1   # Gazebo messaging on loopback only' >> ~/.bashrc
source ~/.bashrc
```
Every terminal that starts something Gazebo-related (Gazebo, PX4, `camera_bridge`) needs it.
Open new terminals, or `source ~/.bashrc` in the open ones, and restart the whole sim once.
Mixed settings (some processes on loopback, some not) won't see each other.

---

## Phase 1 — Fly circles from your own code

### 1A. ArduPilot: circle with acceleration feed-forward (pymavlink)

**T1**
```bash
gz sim -v4 -r iris_runway.sdf
```
**T2**
```bash
ap
cd ~/drone/ardupilot/ArduCopter && sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console
```
Open QGC. Wait until MAVProxy shows the EKF is using GPS (`EKF3 IMU0 is using GPS`).

**T3**
```bash
ap
python3 ~/drone/scripts/ap_circle.py
```
It takes off to 5 m, flies to a point 5 m north, then flies 2 laps at 2 m/s facing the direction
of travel, prints the radius error, and lands. Now run the comparison:
```bash
python3 ~/drone/scripts/ap_circle.py --no-accel
python3 ~/drone/scripts/ap_circle.py --speed 4
python3 ~/drone/scripts/ap_circle.py --speed 4 --no-accel
```
Write the four RMS numbers into the results table at the end of this guide. The *mean* error is
negative without acceleration because the drone cuts inside the circle: nothing tells it to
pull towards the centre, so it only reacts once it has already drifted off. That's
feed-forward vs feedback, a classic interview question.

### 1B. PX4: offboard circle in C++ over ROS 2 (uXRCE-DDS)

**Install the package** (one time):
```bash
cp -r ~/drone/Docs/next_steps/kit/drone_offboard ~/drone/ros2_px4_ws/src/
cd ~/drone/ros2_px4_ws
px4ws
colcon build --packages-select drone_offboard
px4ws
```
The first `px4ws` lets the build find `px4_msgs`. The second picks up the new package.

**T1**
```bash
cd ~/drone/PX4-Autopilot && make px4_sitl gz_x500
```
**T2**
```bash
px4ws && MicroXRCEAgent udp4 -p 8888
```
Open QGC.

**T3**: check the topic names first. PX4 adds `_vN` to topics whose message has a version.
```bash
px4ws
ros2 topic list | grep -E 'vehicle_status|vehicle_local_position'
```
You should see `/fmu/out/vehicle_status_v4` and `/fmu/out/vehicle_local_position_v1`, which
are the node's defaults. If they differ after a PX4 update, pass
`-p status_topic:=... -p position_topic:=...`.

```bash
ros2 run drone_offboard circle_offboard
```
Expected log: `-> Prestream`, `-> Engage`, `-> Climb`, `-> ToStart`, `-> Circle`, a
`radius error ...` line, `-> Return`, `-> Land`, `landed and disarmed - done`.

**Experiments** (one at a time):
```bash
ros2 run drone_offboard circle_offboard --ros-args -p feedforward:=false
ros2 run drone_offboard circle_offboard --ros-args -p speed:=4.0
ros2 run drone_offboard circle_offboard --ros-args -p yaw_mode:=outward -p laps:=1.0
```
**Safety pattern to try:** while it's circling, switch QGC to *Hold*. The node prints
`vehicle left OFFBOARD ... stopping` and exits instead of fighting the pilot. Read `tick()` in
`circle_offboard.cpp` to see how. Interviewers ask "what does your code do when the pilot
takes over?"

Read the code alongside the PX4 docs page *Offboard Mode*. The key points:
- the `OffboardControlMode` heartbeat at >2 Hz
- streaming setpoints *before* switching to OFFBOARD
- NED frames
- `VehicleCommand` for mode changes and arming

### 1C. MAVROS square on both autopilots (the untested script)

**ArduPilot**: T1 and T2 as in 1A, with QGC open. Then:

**T3**
```bash
ros2 launch mavros apm.launch fcu_url:=tcp://127.0.0.1:5762
```
**T4**: make sure the pose is streaming at about 10 Hz or more:
```bash
ros2 topic hz /mavros/local_position/pose
```
If it's silent or about 1–3 Hz, ask ArduPilot for more data on that link and check again:
```bash
ros2 service call /mavros/set_stream_rate mavros_msgs/srv/StreamRate "{stream_id: 0, message_rate: 10, on_off: true}"
```
Then fly:
```bash
python3 ~/drone/scripts/square_mission_mavros.py --autopilot ardupilot
```

**PX4**: stop everything, then T1 is `make px4_sitl gz_x500` (as in 1B). Open QGC. You don't
need the XRCE agent here, but it doesn't hurt.

**T3**
```bash
ros2 launch mavros px4.launch fcu_url:=udp://:14540@127.0.0.1:14557
```
**T4**
```bash
python3 ~/drone/scripts/square_mission_mavros.py --autopilot px4
```
Don't run `circle_offboard` at the same time: two programs streaming setpoints will fight.

If something fails, the log line names the step (`set mode`, `arm`, …). The reason is in
QGC's message list or the pxh/MAVProxy console.

---

## Phase 2 — Map with a depth camera, then fly without GPS

### Why the extra setup
- **PX4's worlds are flat grey.** Camera odometry needs texture to track, so you generate a
  textured "yard".
- **`x500_depth`'s colour and depth images don't line up.** Its 1920×1080 colour camera and its
  640×480 depth camera have different fields of view, so the pixels don't correspond. RTAB-Map
  needs them registered. `x500_rgbd` has one RGB-D sensor (640×480 at 15 Hz) that an integrated
  GPU can render.
- **PX4 only spawns models from its own folder.** So the drone is already placed in the world,
  and PX4 *attaches* to it (standalone mode). Your PX4 tree stays untouched.

### 2A. Generate the world (one time)
```bash
cp -r ~/drone/Docs/next_steps/kit/sim/* ~/drone/sim/
python3 ~/drone/sim/make_mapping_yard.py
```
This creates `~/drone/sim/textures/*.png` and `~/drone/sim/worlds/mapping_yard.sdf`. The layout:
- crates in a ring 8.5–13 m from the centre
- pillars and a wall further out
- the area inside 7 m is clear for flying

Try `--seed 7` for a different layout.

### 2B. Start the simulator and attach PX4
**T1**
```bash
~/drone/sim/start_yard.sh
```
When RTAB-Map's own viewer is also running, use `HEADLESS=1 ~/drone/sim/start_yard.sh` to save
GPU and RAM.

**T2**
```bash
cd ~/drone/PX4-Autopilot
PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=mapping_yard PX4_SYS_AUTOSTART=4001 PX4_GZ_MODEL_NAME=x500_rgbd_0 ./build/px4_sitl_default/bin/px4
```
`PX4_GZ_WORLD=mapping_yard` is required. Airframe 4001 defaults the world name to `default`,
so without it PX4 waits for a world that doesn't exist.

Within a few seconds T2 should print these lines, in this order:
```
INFO  [init] Gazebo world is ready
INFO  [init] PX4_GZ_MODEL_NAME set, PX4 will attach to existing model
INFO  [gz_bridge] world: mapping_yard, model: x500_rgbd_0
INFO  [mavlink] mode: Normal, data rate: 4000000 B/s on udp port 18570 remote port 14550
INFO  [px4] Startup script returned successfully
pxh>
```
`Preflight Fail: No connection to the GCS` is fine until QGC connects. **Wrong:** a string of
`Waiting for Gazebo world...` lines, then `Timed out waiting for Gazebo world` and
`Startup script returned with return value: 256`. You still get a `pxh>` prompt, but nothing
is running (no MAVLink, no XRCE), so QGC stays *Disconnected*.

**T3**
```bash
px4ws && MicroXRCEAgent udp4 -p 8888
```
T3 should print `create_client`, then `session established`, then a list of
`create_datawriter`/`create_datareader` lines. Silence means PX4 isn't running properly in T2.

Open QGC. Within about 5 s:
- the purple *Disconnected* banner is replaced by the toolbar
- the flight mode shows (Hold or Position)
- the GPS icon shows about 10 satellites
- after 10–20 s it reads **Ready To Fly**
- a red vehicle arrow appears on the map in Zurich (PX4's default home)

Sanity check: Takeoff (left bar) → slide to confirm. The drone in Gazebo climbs to the
takeoff height (2.5 m by default) and hovers, and QGC's altitude goes up. Then Land, and wait until it disarms by itself.
Do this before adding anything else.

### 2C. Camera into ROS 2
**T4**
```bash
px4ws && ros2 launch drone_offboard camera_bridge.launch.py
```
**T5**: check it:
```bash
ros2 topic hz /camera/image           # about 10-15 Hz
ros2 topic hz /camera/depth_image
ros2 topic hz /imu                    # about 250 Hz: the drone's IMU, used in 2D to keep the map level
ros2 run rqt_image_view rqt_image_view   # pick /camera/image
ros2 run tf2_ros tf2_echo base_link camera_optical_frame
```
The first second of images can be black while the scene loads. That's normal. The TF should read
translation `[0.2, 0, 0]` and RPY degrees about `[-110, 0, -90]`, which is an optical frame
tilted 20° down.

Harmless messages you'll see here:
- **rqt_image_view** prints `Could not find the Qt platform plugin "wayland"`. Qt then falls
  back to X11 and the window still opens, sometimes behind others. Choose `/camera/image` in the
  top-left dropdown. You should see the textured floor with crates near the top edge. To silence
  the message, start it with `QT_QPA_PLATFORM=xcb` in front. The `class_loader ... SEVERE WARNING`
  on Ctrl+C is rqt's normal shutdown noise.
- **tf2_echo** first prints `Invalid frame ID "base_link" ... frame does not exist`, because it
  hasn't received `/tf_static` yet. Then it prints the transform `At time 0.0`, since static
  transforms carry no timestamp.

### 2D. Build a map with RTAB-Map (GPS still on)
Install it once:
```bash
sudo apt install ros-jazzy-rtabmap-ros
```
**T5**
```bash
ros2 launch rtabmap_launch rtabmap.launch.py \
    rgb_topic:=/camera/image depth_topic:=/camera/depth_image camera_info_topic:=/camera/camera_info \
    frame_id:=base_link approx_sync:=true use_sim_time:=true qos:=1 \
    database_path:=$HOME/drone/maps/yard.db rtabmap_args:="--delete_db_on_start" \
    odom_args:="--OdomF2M/BundleAdjustment 0" imu_topic:=/imu wait_imu_to_init:=true \
    rtabmap_viz:=true
```
Start it only once Gazebo has been running for a while (T1–T4 up, PX4 at `pxh>`). If odometry
initialises on the black frames from while the world is still loading, it never tracks
(`Not enough inliers 0/20 (matches=1)` forever). If that happens, Ctrl+C T5 and start it again.

`imu_topic:=/imu wait_imu_to_init:=true` gives RTAB-Map the drone's IMU. It starts odometry
aligned with gravity, and adds a gravity link to every map node, so the loop-closure optimization
keeps the map level. Same lap, measured: the floor tilt of the saved map dropped from 1.28° to
0.20° (3 cm per 10 m), with tracking unchanged. `/imu` comes from `camera_bridge.launch.py`.
You need the 2026-11-20 kit version or later (see the update block below).

`odom_args` switches off odometry's local bundle adjustment. On this laptop that cut the
processing time per frame from 81 ms to 33 ms with the same tracking quality. With it on, a
growing local map pushed odometry to 150 ms per frame, which is only about 5 Hz.

`qos:=1` (reliable) is required. The default `qos:=0` means "system default", which for a DDS
subscriber is *best effort*. With about 1 MB per image, best effort loses most frames, so
odometry runs at about 1 Hz and gets lost at takeoff. The symptom in T5 is a stream of
`The time difference between rgb and depth frames is high (diff=0.064s ...)` warnings.
Measured on this setup: `qos:=0` gave about 1–3 odometry frames/s, `qos:=1` gave about 14.

**T6**: confirm the odometry topic and rate, with the drone still on the ground:
```bash
ros2 topic list | grep odom          # expect /rtabmap/odom
ros2 topic hz /rtabmap/odom          # expect about 8-15 Hz
```
About 1–3 Hz means `qos:=1` is missing. About 5 Hz means `odom_args` is missing, or the
machine is too busy: run Gazebo with `HEADLESS=1`, and close anything heavy.

In flight it drops (measured on this laptop: 15 Hz on the ground, about 3.5 Hz during the lap).
That's because rtabmap_viz and rtabmap are busy with the growing map, so odometry gets less CPU and
skips frames (`Dropping image/scan data` in T5). With the slow legs, that was still enough: there
were 0 lost frames over the lap.

`circle_offboard` needs the 2026-11-19 kit version or later. Older builds dash about 4 m/s to the
circle start while turning 90° at about 150°/s, which loses visual odometry within a second
(the panel goes red right after `-> ToStart`). The new version flies both straight legs at
`speed` and turns at most 15°/s.

To update `drone_offboard` from the kit: this covers the slow legs (2026-11-19) and the IMU on
`/imu` (2026-11-20). Then restart T4 so the bridge picks up the IMU.
```bash
cp ~/drone/Docs/next_steps/kit/drone_offboard/src/circle_offboard.cpp ~/drone/ros2_px4_ws/src/drone_offboard/src/
cp ~/drone/Docs/next_steps/kit/drone_offboard/config/rgbd_bridge.yaml ~/drone/ros2_px4_ws/src/drone_offboard/config/
cp ~/drone/Docs/next_steps/kit/drone_offboard/launch/camera_bridge.launch.py ~/drone/ros2_px4_ws/src/drone_offboard/launch/
cd ~/drone/ros2_px4_ws && px4ws && colcon build --packages-select drone_offboard
```
Fly a slow mapping lap, facing outwards at the crates:
```bash
px4ws
ros2 run drone_offboard circle_offboard --ros-args -p altitude:=2.5 -p radius:=5.0 -p speed:=0.8 -p yaw_mode:=outward -p laps:=1.0
```
Watch the 3D map grow in rtabmap_viz. Correct looks like this:
- The *Odometry* panel never turns red. Red means odometry is lost, and nothing is added to the
  map until it recovers.
- The 3D map has one flat floor, with the crates forming a ring.
- When the lap closes you should see a **loop closure**: the map snaps into alignment, with
  green and purple links in the graph view.

Loop closures between frames taken on the ground before takeoff don't count, because the drone is
just seeing the same spot again. Then fly another
lap with `yaw_mode:=tangent` for different viewpoints.
```bash
ros2 run drone_offboard circle_offboard --ros-args -p altitude:=2.5 -p radius:=5.0 -p speed:=0.8 -p yaw_mode:=tangent -p laps:=1.0
```
**Keep the results**
- Save the point cloud as a `.ply`. In rtabmap_viz, the *File → Export…* entries are greyed out
  while mapping runs. Click the **Pause** button (red ‖ in the toolbar) first, then
  *File → Export 3D clouds…*, then Pause again to resume. Or, more reliably, do it from the
  database after mapping. Ctrl+C T5 first, so RTAB-Map finishes writing the file:
  ```bash
  rtabmap-export --cloud --max_range 10 --output_dir ~/drone/maps ~/drone/maps/yard.db
  ```
  This writes `~/drone/maps/yard_cloud.ply`, about 1.3 M points and 40 MB for two laps.
  `--max_range 10` matters: the default of 4 m cuts off most of the crates. To view it, install
  MeshLab with `sudo apt install meshlab`.
- Browse the database later with `rtabmap-databaseViewer ~/drone/maps/yard.db`.
- Map tilt: camera-only odometry can't sense gravity, so roll and pitch drift slowly. Without
  the IMU arguments, a two-lap map came out tilted 3.0°. With them, the saved map stays within
  about 0.2°. The odometry itself still drifts a little (about 0.8°), but the gravity links
  correct the map. That's an interview point: it's what the "I" in VIO is for.
- 2E runs RTAB-Map's odometry node on its own, without the IMU arguments. There, `/rtabmap/odom`
  feeds EKF2, which fuses the IMU itself, and no map is built.
- Keep a **GPS baseline** for the comparison in 2E. After landing, in a plain terminal:
  ```bash
  python3 ~/drone/scripts/ate_from_ulog.py
  ```
  It prints PX4's position error against the simulator's ground truth and saves a plot next to
  the log (`~/drone/PX4-Autopilot/build/px4_sitl_default/rootfs/fs/log/<date>/*_ate.png`).

If odometry keeps getting lost (red screen in rtabmap_viz, `Not enough inliers` in T5):
- check `ros2 topic hz /rtabmap/odom` first. If it's well below 10 Hz, add `qos:=1` (see above).
- once it's lost, it rarely recovers by itself. Land, Ctrl+C T5, and start it again with the
  drone on the ground. Use rtabmap_viz *Edit → Delete memory*, or keep `--delete_db_on_start`,
  so the broken map isn't kept.
- fly slower (`speed:=0.5`)
- keep altitude at 2–3 m so the camera sees crates *and* floor
- check that T4 is running (no TF, no odometry)

### 2E. GPS-denied flight: vision replaces GPS in EKF2
Data path: camera → RTAB-Map visual odometry (`/rtabmap/odom`) → `vio_to_px4.py` (ROS FLU
to PX4 FRD) → `/fmu/in/vehicle_visual_odometry` → EKF2.

Two rules, both learned the hard way (2026-11-27):
- **Don't fuse vision yaw** (`EKF2_EV_CTRL 3`, not 11). The vision frame has no north: its 0° is
  wherever the drone faced at start, while the compass says 90° (east). With both enabled, EKF2
  switches heading source every time vision pauses for 0.4 s or more ("vision data stopped"), and
  resets the heading to the other source's value. In QGC the heading flickers 0° ↔ 90°, pxh shows
  `Preflight Fail: heading estimate invalid`, and an arm ends in a failsafe. With bit 3 off, the
  compass gives the heading, and EKF2 learns the vision frame's rotation from the attitudes and
  rotates the vision position for you. (On a real indoor drone with an unusable compass, you'd do
  the opposite: `EKF2_EV_CTRL 11` plus `EKF2_MAG_TYPE 5` (None), and then vision must never pause.)
- **Run odometry only, without the mapping node or the viewer.** EKF2 needs vision at least every
  0.4 s, without exception. With the full RTAB-Map launch plus rtabmap_viz, the 1 MB images going to
  three subscribers on a busy laptop arrived in bunches. Odometry then dropped frames and left
  37 gaps of 0.4–0.7 s. Odometry alone gave a steady 15 Hz.

Measured with this exact procedure in an isolated sim: 15 Hz vision, 0 gaps over 0.4 s,
1 heading reset (the normal one at takeoff), full lap and landing, **ATE 0.089 m** (GPS baseline
0.059 m).

Terminals: T1 Gazebo, T2 PX4, T3 agent, T4 camera bridge, T5 odometry, T6 `vio_to_px4`,
T7 flight. Start every one in a fresh terminal, with `GZ_IP` set (0.4). Use plain terminals,
never `ap`.

1. **T1–T4** exactly as in 2B/2C (`HEADLESS=1 ~/drone/sim/start_yard.sh`, the 2B PX4
   command, the agent, `camera_bridge.launch.py`). Wait for `pxh>` in T2.

2. **T2** (`pxh>`), **once**: switch EKF2 from GPS to vision, then restart PX4:
   ```
   param set EKF2_EV_CTRL 3
   param set EKF2_HGT_REF 3
   param set EKF2_GPS_CTRL 0
   param set EKF2_EV_DELAY 50
   param set EKF2_MAG_TYPE 0
   shutdown
   ```
   - `EKF2_EV_CTRL 3` = bits 0 and 1: vision horizontal and vertical position. No vision yaw.
   - `EKF2_HGT_REF 3` = vision is the height reference.
   - `EKF2_GPS_CTRL 0` = no GPS.
   - `EKF2_EV_DELAY 50` covers about 50 ms of camera-to-PX4 latency.
   - `EKF2_MAG_TYPE 0` = compass on (the default), which provides the heading.

   PX4 saves parameters automatically. Start it again with the same T2 command from 2B, and wait
   for `pxh>`. Next time you only need the restart, since the parameters stay.

   **To see the drone move on QGC's map**, give EKF2 a map origin. Do it now, right after PX4
   starts and **before T5/T6**. In `pxh>`:
   ```
   commander set_ekf_origin 47.397742 8.545594 488
   ```
   pxh answers `New NED origin (LLA): 47.39774...`. That's PX4's default home in Zurich, which
   QGC's map already shows. Without an origin, vision-only EKF2 has only a *local* position. QGC
   draws the drone from latitude/longitude, so the icon stays put and only turns. That's why
   the lap looked like spinning in place, although the drone really flew the 5 m circle.
   The origin isn't saved: set it again after every PX4 restart. **Never set it once T6 is
   running.** Tested: EKF2 then shifted its local position by about 5,000 km, and the flight
   ended in "invalid setpoints" and a failsafe landing.

3. **T5**: visual odometry on its own, with the drone **on the ground**:
   ```bash
   ros2 run rtabmap_odom rgbd_odometry --OdomF2M/BundleAdjustment 0 --ros-args -r __ns:=/rtabmap \
       -p frame_id:=base_link -p odom_frame_id:=odom -p approx_sync:=true -p use_sim_time:=true \
       -p qos:=1 -p qos_camera_info:=1 -p always_process_most_recent_frame:=false \
       -r rgb/image:=/camera/image -r depth/image:=/camera/depth_image -r rgb/camera_info:=/camera/camera_info
   ```
   It prints `Odom: quality=...` about 15 times a second. Quality should be in the hundreds, never 0.
   It publishes `/rtabmap/odom`, the same topic as the full launch, so nothing else changes.

4. **T6**: the bridge to PX4:
   ```bash
   px4ws && ros2 run drone_offboard vio_to_px4.py
   ```
   Every 5 s: `tracking: sent ...`. Expect **10–15 Hz**. Below about 8 Hz, don't fly yet: free some
   CPU (close rtabmap_viz or rqt if they're still open, and minimize QGC).

5. **Check in `pxh>`** that EKF2 is using vision:
   ```
   listener estimator_status_flags
   listener vehicle_local_position
   ```
   - `estimator_status_flags`:
     - `cs_ev_pos: True`, `cs_ev_hgt: True`
     - `cs_mag_hdg: True` (compass heading)
     - `cs_ev_yaw: False`, `cs_gnss_pos: False`
   - `vehicle_local_position`: `xy_valid: True`. Run it twice, a few seconds apart:
     `heading_reset_counter` must not keep growing.
   - In QGC, the heading stays steady at about 90°. QGC will complain about GPS and global
     position. Expected: everything here uses *local* position.

6. **T7: fly**, slowly at first:
   ```bash
   px4ws
   ros2 run drone_offboard circle_offboard --ros-args -p altitude:=2.5 -p radius:=5.0 -p speed:=0.5 -p yaw_mode:=outward -p laps:=1.0
   ```
   If vision stops in the air (`vision data stopped` in pxh), EKF2 loses position and PX4 runs its
   failsafe (descend/land). That's correct behaviour, and worth seeing once. It's a simulator, so
   crash freely.

   **To watch it in 3D**, attach Gazebo's viewer to the headless simulator. Open it any time and
   close it any time; the simulation keeps running. Use a new terminal:
   ```bash
   source ~/drone/PX4-Autopilot/build/px4_sitl_default/gz_env.sh
   export GZ_SIM_RESOURCE_PATH=$HOME/drone/sim/models:$HOME/drone/sim/worlds:$GZ_SIM_RESOURCE_PATH
   gz sim -g
   ```
   (Or start T1 without `HEADLESS=1`, which opens the viewer together with the simulator.)
   The viewer costs GPU and CPU, and vision is EKF2's only position source here. Before flying,
   check that T6 still reports 10–15 Hz. If it drops below about 8 Hz, close the viewer.
   Measured on this laptop (2026-11-27), same lap:
   - without the viewer: 23 ms per odometry frame, 44 ms camera delay, ATE 0.053 m
   - with the viewer: 60 ms per frame, 112 ms delay, ATE 0.130 m

   It still flew fine, but the error more than doubled, because the 50 ms `EKF2_EV_DELAY` no longer
   matched the real delay. That makes a nice extra experiment: with the viewer open, try
   `EKF2_EV_DELAY 100`.

7. **Measure** after landing:
   ```bash
   python3 ~/drone/scripts/ate_from_ulog.py
   ```
   Compare with the GPS baseline. The "heading offset" line should be small, a few degrees,
   because the compass anchors the heading to north. The script removes it before measuring.

**Experiments** (one change per flight, record the ATE):
- `EKF2_EV_DELAY` 0 / 50 / 100: wrong delay shows up as wobble and a larger error
- `speed` 0.5 / 1.0 / 1.5
- `EKF2_EV_CTRL 7`: also fuse vision velocity (bits 0–2)
- 3 laps vs 1 lap: pure visual odometry drifts with distance (`vio_to_px4.py` uses
  `/rtabmap/odom`, which has no loop-closure correction)

**When you're done with Phase 2, restore GPS.** These parameters persist, and
`make px4_sitl gz_x500` would otherwise also start without GPS. In `pxh>`:
```
param set EKF2_EV_CTRL 0
param set EKF2_HGT_REF 1
param set EKF2_GPS_CTRL 7
param set EKF2_EV_DELAY 0
shutdown
```
Then close every Phase 2 terminal (T1–T7, including the Gazebo viewer). Phase 3 starts PX4 with
`make px4_sitl gz_x500`, which launches its own Gazebo with PX4's default world, and two
simulators must not run at once. The EKF origin from 2E isn't saved, so there's nothing to undo
there. Before Phase 3, make sure `GZ_IP` is set (0.4). Phase 3 adds another Docker network
(`172.30.0.1`), which is one more interface Gazebo could otherwise pick.

To check the restore: after starting PX4 for Phase 3, `listener estimator_status_flags` in
`pxh>` should show `cs_gnss_pos: True` and `cs_ev_pos: False` within about 20 s.

---

## Phase 3 — Companion computer

On a real drone, the ROS 2 side runs on a Raspberry Pi or Jetson wired to the flight
controller. Here a Docker container plays that computer, with its own IP (`172.30.0.10`) on its
own network. PX4 (on the laptop) talks to it over UDP, as it would over a serial or Ethernet link.

```
 laptop 172.30.0.1                                  container "companion" 172.30.0.10
 ┌──────────────────────────────┐   UDP 8888      ┌─────────────────────────────────┐
 │ Gazebo + PX4 SITL + QGC      │ <────────────>  │ MicroXRCEAgent (respawns)       │
 │ uxrce_dds_client             │   (XRCE-DDS)    │ circle_offboard (mission:=true) │
 └──────────────────────────────┘                 └─────────────────────────────────┘
```

### 3A. Build the companion image
The package from 1B already contains `companion.launch.py`. Rebuild if you've changed anything:
```bash
cd ~/drone/ros2_px4_ws && px4ws && colcon build --packages-select drone_offboard
```
Then:
```bash
cp ~/drone/Docs/next_steps/kit/companion/{Dockerfile,compose.yaml,deploy.sh,drone-companion.service,.gitignore} ~/drone/companion/
~/drone/companion/deploy.sh
```
`deploy.sh` copies `ros2_px4_ws/install` into the image (like flashing a target) and builds it.
The first run pulls `ros:jazzy-ros-base` (several hundred MB) into Docker's storage.

### 3B. Point PX4 at the companion
**T1**: `cd ~/drone/PX4-Autopilot && make px4_sitl gz_x500`, then in `pxh>`:
```
param set UXRCE_DDS_AG_IP -1407320054
shutdown
```
`-1407320054` is `172.30.0.10` packed into a signed int32. Check it with
`python3 ~/drone/PX4-Autopilot/Tools/convert_ip.py 172.30.0.10`. That bit-packing is a nice
embedded detail to mention in interviews.

Stop the laptop's own agent if one is running. Start the companion, then PX4 again:

**T2**
```bash
cd ~/drone/companion && docker compose up -d && docker compose logs -f
```
**T1**
```bash
make px4_sitl gz_x500
```
Open QGC. In T2's log, the agent should report `session established`.

Check that the topics are visible from the laptop:
```bash
px4ws && ros2 topic list | grep fmu
```
If the list is empty, check inside the container first:
`docker exec companion bash -ic "ros2 topic list | grep fmu"`. If the topics show up there, it's
DDS discovery across the Docker network. Fix it with
`export ROS_STATIC_PEERS=172.30.0.10` on the laptop.

### 3C. Fly the mission from the companion
```bash
cd ~/drone/companion
docker compose down
MISSION=true docker compose up -d
docker compose logs -f
```
About 10 s after start, `circle_offboard` inside the container arms and flies 3 laps.

### 3D. Failure tests (the part interviewers like most)
First, make the offboard-loss reaction easy to see. In `pxh>`:
```
param set COM_OBL_RC_ACT 5
```
That's *Hold* when offboard control is lost for longer than `COM_OF_LOSS_T` (1 s). Try 4 (*Land*)
on another run.

1. **The agent process crashes** mid-flight:
   ```bash
   docker exec companion pkill -9 MicroXRCEAgent
   ```
   The launch file restarts it after 2 s, but the setpoint stream has a gap longer than 1 s.
   PX4 switches to Hold, and `circle_offboard` sees it left OFFBOARD and exits. Watch it in
   QGC and in `docker compose logs`.
2. **The whole companion dies**:
   ```bash
   docker kill companion
   ```
   Same failsafe. Bring it back with `docker compose up -d`.
3. **Bad link** (stretch goal): add `cap_add: [NET_ADMIN]` under the `companion:` service in
   `compose.yaml` (the image already has `tc`). Recreate it with
   `docker compose up -d --force-recreate`, then:
   ```bash
   docker exec companion tc qdisc add dev eth0 root netem delay 150ms 30ms loss 5%
   ```
   Fly the circle and compare the radius error with a clean link. Increase the loss until
   offboard drops out. Remove the impairment with
   `docker exec companion tc qdisc del dev eth0 root`.

### 3E. Restore when done
In `pxh>`:
```
param set UXRCE_DDS_AG_IP 2130706433
param set COM_OBL_RC_ACT 0
```
`2130706433` is 127.0.0.1. Then:
```bash
cd ~/drone/companion && docker compose down
```

### 3F. On real hardware, the differences are
- **Architecture.** A Pi 5 or Jetson is arm64, so build the workspace on the device (or use
  `docker buildx --platform linux/arm64`). The laptop's `install/` won't run there.
- **Link.** It's serial, not UDP:
  - on the companion: `MicroXRCEAgent serial --dev /dev/ttyAMA0 -b 921600`
  - on PX4: `UXRCE_DDS_CFG` = TELEM2 and `SER_TEL2_BAUD` = 921600
- **Autostart.** `kit/companion/drone-companion.service` is a systemd unit that runs
  `docker compose up -d` at boot.

---

## Results table (fill it in, put it in your README)

| Run | Autopilot | Method | Speed | Radius RMS / ATE |
|---|---|---|---|---|
| 1A | ArduPilot | pos+vel+acc | 2 m/s | 0.01m |
| 1A | ArduPilot | pos+vel | 2 m/s | 0.28m |
| 1A | ArduPilot | pos+vel+acc | 4 m/s | 0.25m |
| 1B | PX4 | pos+vel+acc | 2 m/s | |
| 1B | PX4 | pos only | 2 m/s | |
| 2D | PX4 | GPS EKF, ATE | 0.8 m/s | |
| 2E | PX4 | vision EKF, ATE, EV_DELAY 50 | 0.5 m/s | |
| 3D | PX4 | via companion, clean / 150 ms delay | 1.5 m/s | |

## Portfolio checklist
- One GitHub repo with a README: the results table above, a 60–90 s screen recording of a
  GPS-denied flight with the map building, the ATE plot, and a point-cloud screenshot.
- Commit `drone_offboard`, `sim/make_mapping_yard.py`, `sim/models/x500_rgbd`,
  `scripts/`, `companion/`. Leave out generated textures, worlds, maps and `install/`.
- In the README, explain three decisions:
  - why the stock depth model couldn't be used (unregistered RGB and depth)
  - why `timestamp = 0` in `vio_to_px4.py` (sim time vs the uXRCE-DDS timesync)
  - what happens when the companion dies (COM_OBL_RC_ACT)

## Troubleshooting
| Symptom | Fix |
|---|---|
| `MicroXRCEAgent: command not found`, or `px4_msgs` not found | type `px4ws` |
| `circle_offboard` stuck in `WaitForPx4` | Is the agent running? Do the topic names match `ros2 topic list`? Is PX4's clock moving? (See the next row.) |
| 2E: QGC heading flickers 0° ↔ 90°; pxh says `heading estimate invalid`, or a failsafe right after arming | Vision yaw is fighting the compass. Use `EKF2_EV_CTRL 3` (not 11) and run the odometry node on its own (2E rules). |
| Mid-session everything stalls: `vio_to_px4.py` says `sent 0.0 Hz`, `ros2 topic hz /clock` gets nothing, and pxh `listener vehicle_local_position` shows a timestamp that stops increasing | Gazebo's messaging lost its network link (0.4). Restart the whole sim (T1 onwards) with `GZ_IP=127.0.0.1` set in every terminal. |
| Stuck in `Engage` | Is QGC open? Read the pxh messages ("Arming denied ..."). |
| PX4 in 2B prints `Waiting for Gazebo world...`, then `Timed out` | Add `PX4_GZ_WORLD=mapping_yard` (airframe 4001 defaults to `default`). Start `start_yard.sh` first. Is `PX4_GZ_MODEL_NAME=x500_rgbd_0` spelled exactly? |
| QGC says *Disconnected* in 2B | T2 failed at startup, even though it shows `pxh>`. Scroll up in T2 for `ERROR [init]`. |
| No `/camera/*` topics | Is T4 (`camera_bridge.launch.py`) running? Run `gz topic -l \| grep rgbd`. |
| RTAB-Map: `Did not receive data since 5 seconds` | Wrong topic names, or `use_sim_time:=true` without the `/clock` bridge (T4) |
| RTAB-Map: odometry red/lost right after takeoff, many `time difference between rgb and depth frames is high` warnings, `/rtabmap/odom` at about 1 Hz | Add `qos:=1` to the rtabmap launch (best-effort QoS drops most large image messages) |
| RTAB-Map: odometry red right after `-> ToStart` | Old `circle_offboard` with a fast 90° turn. Rebuild it from the kit (2D). Also check that `/rtabmap/odom` is at 8 Hz or more. |
| EKF2 won't use vision (`cs_ev_pos: False`) | Is `vio_to_px4.py` tracking? Did you restart PX4 after the param change? Try a larger `EKF2_EV_DELAY`. |
| Normal PX4 sim has no GPS position after Phase 2 | Run the restore block at the end of 2E |
| `docker compose up`: "Pool overlaps with other one" | Change the subnet and IP in `compose.yaml`, and convert the new IP for `UXRCE_DDS_AG_IP` |
| `import cv2` NumPy error | `PYTHONNOUSERSITE=1` in front of the command (0.3) |
