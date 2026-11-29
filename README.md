# Drone autonomy lab: offboard control, RGB-D mapping and GPS-denied flight

A simulation lab built on **PX4 and ArduPilot SITL, Gazebo Harmonic and ROS 2 Jazzy**, in four steps:

1. Fly trajectories from my own code on both autopilots.
2. Map a textured yard with a depth camera (RTAB-Map).
3. Fly **without GPS**, with camera odometry as EKF2's only position source.
4. Move the ROS 2 side onto a containerised "companion computer".

Every result below is measured against the simulator's ground truth.

https://github.com/user-attachments/assets/73e306d3-5e01-4072-b4ed-2debd45f15ef

*GPS-denied flight, camera only: QGC (left) draws the circle from PX4's vision-based estimate,
and Gazebo (right) shows the simulated yard.*

![GPS-denied flight: PX4 estimate vs ground truth](docs/images/ate_2e_gps_denied.png)

## Results

| Step | Autopilot | Experiment | Speed | Result |
|---|---|---|---|---|
| 1A | ArduPilot | circle, position + velocity + acceleration feed-forward | 2 m/s | radius RMS **0.01 m** |
| 1A | ArduPilot | circle, position + velocity only | 2 m/s | radius RMS 0.28 m |
| 1A | ArduPilot | circle, with acceleration feed-forward | 4 m/s | radius RMS 0.25 m |
| 1B | PX4 | offboard circle in C++ over uXRCE-DDS, with feed-forward | 2 m/s | tracking error **0.38 m** RMS (radius RMS 0.12 m) |
| 1B | PX4 | same, position setpoints only | 2 m/s | tracking error 2.32 m RMS: trails its setpoint by 2.3 m (radius RMS 0.08 m) |
| 2D | PX4 | GPS EKF2 vs ground truth (ATE) | 0.8 m/s | **0.059 m** |
| 2D | – | RTAB-Map visual odometry vs ground truth | 0.8 m/s | 0.079 m (1 lap); 0.137 m over 86.5 m (2 laps, 0.24 % drift) |
| 2D | – | map floor tilt without / with IMU gravity links | 0.8 m/s | 1.28° → **0.20°** |
| 2E | PX4 | **GPS-denied**: vision-only EKF2 vs ground truth (ATE) | 0.5 m/s | **0.053 m** |
| 3C | PX4 | 3-lap mission run from the companion container | 1.5 m/s | radius RMS 0.08 m |

Feed-forward vs feedback, seen on both autopilots:
- **ArduPilot**, without the acceleration term, cuts inside the circle (mean radius error negative).
  Nothing tells it to pull towards the centre, so feedback only reacts once it has drifted.
- **PX4**, with position setpoints only, needs a large position error to keep moving at 2 m/s.
  It trailed 27° (2.3 m) behind its setpoint, yet still flew a circle of the right *size*, so its
  radius error (0.08 m) looked *better* than with feed-forward. Measuring the true position
  against the setpoint at the same moment shows the real picture: 2.32 m vs 0.38 m. The lesson:
  pick an error metric that matches the goal. Radius error checks the shape; tracking error
  checks timing too.

With vision only (2E), EKF2 held the true path to 5 cm, as well as the GPS baseline in this simulation.
![GPS baseline](docs/images/ate_2d_gps_baseline.png) ![Visual odometry vs truth](docs/images/visual_odometry_vs_truth.png)

## Architecture

```
 Gazebo (yard world, x500 + RGB-D camera + IMU)
   │ gz-transport              ┌──────────────────── ROS 2 Jazzy ────────────────────┐
   ├─► PX4 SITL ◄── uXRCE-DDS ──► circle_offboard (C++): offboard setpoints          │
   │     EKF2  ◄── /fmu/in/vehicle_visual_odometry ◄── vio_to_px4.py (FLU → FRD)     │
   │                                                     ▲                           │
   └─► ros_gz_bridge ─► /camera/{image,depth_image,camera_info}, /imu, /clock        │
                          └─► RTAB-Map rgbd_odometry ─► /rtabmap/odom ┘   (+ mapping) │
                                                       └─────────────────────────────┘
 Step 3: MicroXRCEAgent + circle_offboard run in a Docker "companion" at 172.30.0.10;
         PX4 reaches it over UDP, as it would over a serial or Ethernet link.
```

## Engineering notes (what broke, how I measured it, what fixed it)

1. **Unregistered RGB-D.** PX4's `x500_depth` has a 1920×1080 colour camera and a separate
   640×480 depth camera with a different field of view, so the pixels don't correspond. I built
   `x500_rgbd`: one `rgbd_camera` sensor, 640×480 at 15 Hz, with RGB and depth aligned
   ([`sim/models/x500_rgbd`](sim/models/x500_rgbd)).
   ![RGB](docs/images/camera_rgb.png) ![depth](docs/images/camera_depth.png)
2. **DDS QoS dropped the images.** RTAB-Map's default `qos:=0` makes its subscriber
   *best effort*. 1 MB images over UDP then lost most fragments, so odometry ran at about 1 Hz
   and was lost at takeoff. `qos:=1` (reliable) gave 14 Hz.
3. **Odometry cost.** Turning off odometry's local bundle adjustment cut the processing time per
   frame from 81 ms to 33 ms, with the same tracking quality.
4. **Trajectories a camera can follow.** The first `circle_offboard` jumped its setpoint to the
   circle start. The drone dashed there at 4 m/s while turning 90° at 147°/s, and visual
   odometry was lost within a second. Both straight legs now glide at lap speed and turn at
   most 15°/s: max 1.18 m/s and 21°/s, 0 lost frames. Separately, the drone landed about 1.5 m
   past the centre on every flight, because LAND was sent while it was still moving. A
   settle-before-land check reduced that to 0.08–0.22 m.
5. **Gravity keeps the map level.** Camera-only odometry can't sense gravity, so the map tilted.
   Bridging the drone's IMU into RTAB-Map adds gravity links to the pose graph. On the same
   lap, the floor tilt went from 1.28° to 0.20°.
   ![RTAB-Map point cloud of the yard](docs/images/point_cloud.png)
   *The yard mapped from two laps (1.34 M points, exported with `rtabmap-export`, shown in
   MeshLab). This map is from before the IMU fix. The streaks at the edge are depth readings near
   the 10 m range limit.*
   ![map](docs/images/map_top_view.png)
6. **GPS-denied flight: two heading sources fighting.** Fusing vision yaw (`EKF2_EV_CTRL 11`)
   in a frame with no north (vision says 0°) against the compass (90°):
   - 37 heading resets in 4 minutes, so arming was denied and a failsafe followed.
   - The trigger was 0.4–0.7 s pauses in the vision feed, past EKF2's 0.4 s
     `2 × EV_MAX_INTERVAL` timeout.

   Fix:
   - `EKF2_EV_CTRL 3`: vision position only, the compass gives heading, and EKF2 learns the
     vision frame's rotation itself.
   - Run RTAB-Map's odometry node on its own, since the mapping node and viewer starved it of
     CPU on a laptop.

   Result: 15 Hz, 0 gaps, 1 heading reset (the normal one at takeoff), **ATE 0.053 m**.
7. **Latency.** RTAB-Map runs on simulation time and PX4's timesync expects wall-clock time, so
   `vio_to_px4.py` sends `timestamp = 0` (PX4 stamps the message on arrival), and
   `EKF2_EV_DELAY` covers the processing delay. Measured: opening the Gazebo viewer raised the
   camera-to-odometry delay from 44 ms to 112 ms, and the ATE from 0.053 m to 0.130 m.
8. **Map origin for indoor flight.** With only a local position, QGC can't place the drone on
   the map (it looked as if it was spinning in place). `commander set_ekf_origin` fixes that, but
   only **before** vision aiding starts. Set afterwards, EKF2 shifted its local position by about
   5,000 km and the flight ended in a failsafe landing.
9. **Infrastructure.** Without `GZ_IP`, gz-transport bound to a Docker bridge address. Its
   long-running connections dropped mid-session: PX4's lockstep clock froze, and so did the
   camera feed. Pinning it with `GZ_IP=127.0.0.1` keeps it on loopback.
10. **Companion computer.**
    - PX4's `UXRCE_DDS_AG_IP` is the agent's IPv4 address packed into a signed int32:
      172.30.0.10 becomes -1407320054.
    - The agent restarts by itself 2 s after being killed.
    - `COM_OBL_RC_ACT` sets what PX4 does when offboard setpoints stop.

    **Failure test:** I killed the companion's XRCE agent (`docker exec companion pkill -9
    MicroXRCEAgent`) mid-lap, at 5 m height, for four values of `COM_OBL_RC_ACT`. Every time, PX4
    reacted 1.02–1.10 s after the last setpoint, which matches `COM_OF_LOSS_T = 1 s`.

    | `COM_OBL_RC_ACT` | PX4 did | Outcome |
    |---|---|---|
    | 5 Hold | braked and hovered in place | waited for the pilot (landed from QGC 54 s later) |
    | 4 Land | descended at 0.7 m/s where it was | on the ground 7.5 s later, 5 m from home (2 runs) |
    | 3 Return | climbed to 10 m, flew home at ≤ 2.8 m/s, landed | on the ground at home (0.0 m) after 21 s |
    | 7 Disarm | cut the motors | fell 5 m and hit the ground at about 9 m/s (a crash) |

    In every case `circle_offboard` saw that PX4 had left OFFBOARD and stopped commanding, rather
    than fighting the failsafe once the agent came back.

    Which to choose depends on the situation:
    - Hold: a pilot can take over.
    - Land: the ground below is safe.
    - Return: needs a valid *global* position (GPS, or an EKF origin when flying on vision) and a
      clear path at the return altitude.
    - Disarm: only for tethered or caged tests.

## Repository layout

```
ros2_ws/src/drone_offboard/   ROS 2 package
    src/circle_offboard.cpp        PX4 offboard circle (state machine, feed-forward, safe legs and landing)
    scripts/vio_to_px4.py          RTAB-Map odometry -> PX4 EKF2 (FLU -> FRD)
    launch/camera_bridge.launch.py Gazebo camera + IMU -> ROS 2, camera TF
    launch/companion.launch.py     what the companion container runs
sim/                          make_mapping_yard.py (textured world), start_yard.sh, models/x500_rgbd
scripts/                      ap_circle.py (ArduPilot, pymavlink), ate_from_ulog.py (ATE from PX4 logs),
                              MAVROS / pymavlink square missions
companion/                    Dockerfile, compose.yaml, deploy.sh, systemd unit
docs/lab_guide.md             the full step-by-step lab notes, including every fix above
```

## Running it

Tested on Ubuntu 24.04 with:
- ROS 2 Jazzy
- Gazebo Harmonic 8.15
- PX4 v1.18 (dev)
- ArduPilot 4.6 (dev)
- `ros-jazzy-rtabmap-ros`
- Docker

The full procedure, with expected output at every step, is in
[docs/lab_guide.md](docs/lab_guide.md). In short, a GPS-denied flight:
```bash
export GZ_IP=127.0.0.1
HEADLESS=1 sim/start_yard.sh                                   # T1: Gazebo + yard
cd PX4-Autopilot && PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=mapping_yard PX4_SYS_AUTOSTART=4001 \
    PX4_GZ_MODEL_NAME=x500_rgbd_0 ./build/px4_sitl_default/bin/px4   # T2 (once: EKF2_EV_CTRL 3, EKF2_HGT_REF 3, EKF2_GPS_CTRL 0)
MicroXRCEAgent udp4 -p 8888                                    # T3
ros2 launch drone_offboard camera_bridge.launch.py             # T4
ros2 run rtabmap_odom rgbd_odometry --OdomF2M/BundleAdjustment 0 --ros-args -r __ns:=/rtabmap \
    -p frame_id:=base_link -p approx_sync:=true -p use_sim_time:=true -p qos:=1 -p qos_camera_info:=1 \
    -p always_process_most_recent_frame:=false -r rgb/image:=/camera/image \
    -r depth/image:=/camera/depth_image -r rgb/camera_info:=/camera/camera_info   # T5
ros2 run drone_offboard vio_to_px4.py                          # T6
ros2 run drone_offboard circle_offboard --ros-args -p altitude:=2.5 -p radius:=5.0 \
    -p speed:=0.5 -p yaw_mode:=outward -p laps:=1.0            # T7
python3 scripts/ate_from_ulog.py                               # error vs ground truth
```
The guide also explains how `sim/models/x500_rgbd` includes PX4's `x500` model, which comes from
the PX4-Autopilot tree, and how `companion/deploy.sh` copies the built ROS 2 workspace into the image.

## Next steps

- Real hardware: an arm64 companion (Raspberry Pi 5 or Jetson), with the XRCE agent on a serial
  link at 921600 baud (`UXRCE_DDS_CFG` set to TELEM2).
- Tightly coupled VIO (camera + IMU, e.g. OpenVINS) instead of camera-only odometry.
- Loop-closure-corrected poses sent to EKF2, to remove the slow drift over many laps.
