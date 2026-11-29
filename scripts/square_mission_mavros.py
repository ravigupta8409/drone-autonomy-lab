#!/usr/bin/env python3
"""
square_mission_mavros.py - fly a 10 m square through MAVROS (ROS 2 Jazzy).

One script for both autopilots:
  ArduPilot: GUIDED mode, takeoff command, position setpoints, LAND
  PX4:       stream setpoints, OFFBOARD mode, position setpoints, AUTO.LAND

Before running, start the simulator, QGC and MAVROS (see the guide), then in a
plain terminal (no `ap`):
  source /opt/ros/jazzy/setup.bash
  python3 ~/drone/scripts/square_mission_mavros.py --autopilot ardupilot
  python3 ~/drone/scripts/square_mission_mavros.py --autopilot px4

Positions are in MAVROS's local ENU frame: x = east, y = north, z = up,
measured from where the drone was when the script started.
"""
import argparse
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

ALT = 5.0        # metres above the start point
SIDE = 10.0      # square side, metres
REACHED = 0.7    # metres: close enough to count as "arrived"
RATE_HZ = 20.0   # setpoint stream rate (PX4 OFFBOARD needs > 2 Hz)


class SquareMission(Node):
    def __init__(self, autopilot):
        super().__init__('square_mission')
        self.px4 = autopilot == 'px4'
        self.mode_fly = 'OFFBOARD' if self.px4 else 'GUIDED'
        self.mode_land = 'AUTO.LAND' if self.px4 else 'LAND'

        self.state = State()
        self.pose = None
        self.create_subscription(State, '/mavros/state', self.on_state, 10)
        # MAVROS publishes poses best-effort, so subscribe with sensor-data QoS.
        self.create_subscription(PoseStamped, '/mavros/local_position/pose',
                                 self.on_pose, qos_profile_sensor_data)
        self.sp_pub = self.create_publisher(PoseStamped,
                                            '/mavros/setpoint_position/local', 10)

        self.cli_mode = self.create_client(SetMode, '/mavros/set_mode')
        self.cli_arm = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.cli_takeoff = self.create_client(CommandTOL, '/mavros/cmd/takeoff')

        self.setpoint = None     # (x, y, z) currently streamed, or None
        self.corners = []
        self.corner = 0
        self.pending = None      # (future, step_on_success, description)
        self.done = False
        self.goto('wait_connect')
        self.create_timer(1.0 / RATE_HZ, self.tick)

    # ---------- callbacks ----------
    def on_state(self, msg):
        self.state = msg

    def on_pose(self, msg):
        self.pose = msg.pose.position

    # ---------- helpers ----------
    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def goto(self, step):
        self.step = step
        self.step_t0 = self.now()
        self.get_logger().info(f'-> {step}')

    def elapsed(self):
        return self.now() - self.step_t0

    def call(self, client, request, on_success, what):
        if not client.service_is_ready():
            if self.elapsed() > 5.0:
                self.get_logger().warn(f'{client.srv_name} not available - MAVROS running?')
                self.step_t0 = self.now()
            return
        self.pending = (client.call_async(request), on_success, what)

    def publish_setpoint(self):
        x, y, z = self.setpoint
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = x, y, z
        msg.pose.orientation.w = 1.0   # valid quaternion (yaw 0 = facing east in ENU)
        self.sp_pub.publish(msg)

    def distance_to(self, target):
        p = self.pose
        return math.dist((p.x, p.y, p.z), target)

    # ---------- state machine, runs at RATE_HZ ----------
    def tick(self):
        if self.setpoint is not None:
            self.publish_setpoint()

        if self.pending is not None:
            future, on_success, what = self.pending
            if not future.done():
                return
            self.pending = None
            res = future.result()
            ok = getattr(res, 'mode_sent', getattr(res, 'success', False))
            if ok:
                self.get_logger().info(f'{what}: accepted')
                self.goto(on_success)
            else:
                self.get_logger().warn(f'{what}: refused, retrying in 2 s '
                                       '(check QGC / MAVProxy messages for the reason)')
                self.step_t0 = self.now() + 2.0   # retry the same step after a pause
            return

        if self.elapsed() < 0:
            return
        getattr(self, 'step_' + self.step)()

    def step_wait_connect(self):
        if self.state.connected and self.pose is not None:
            x0, y0, z0 = self.pose.x, self.pose.y, self.pose.z
            # square relative to the start point: east, north, west, south
            self.corners = [(x0 + SIDE, y0, z0 + ALT), (x0 + SIDE, y0 + SIDE, z0 + ALT),
                            (x0, y0 + SIDE, z0 + ALT), (x0, y0, z0 + ALT)]
            self.climb_target = (x0, y0, z0 + ALT)
            if self.px4:
                # PX4 refuses OFFBOARD unless setpoints are already streaming.
                self.setpoint = self.climb_target
                self.goto('prestream')
            else:
                self.goto('set_mode')
        elif self.elapsed() > 5.0:
            self.get_logger().info('waiting for MAVROS connection and local position ...')
            self.step_t0 = self.now()

    def step_prestream(self):
        if self.elapsed() > 2.0:
            self.goto('set_mode')

    def step_set_mode(self):
        self.call(self.cli_mode, SetMode.Request(custom_mode=self.mode_fly),
                  'wait_mode', f'set mode {self.mode_fly}')

    def step_wait_mode(self):
        if self.state.mode == self.mode_fly:
            self.goto('arm')
        elif self.elapsed() > 5.0:
            self.goto('set_mode')

    def step_arm(self):
        self.call(self.cli_arm, CommandBool.Request(value=True),
                  'climb' if self.px4 else 'takeoff', 'arm')

    def step_takeoff(self):   # ArduPilot only: PX4 climbs by following the setpoint
        self.call(self.cli_takeoff, CommandTOL.Request(altitude=ALT),
                  'climb', f'takeoff to {ALT} m')

    def step_climb(self):
        if self.pose.z >= self.climb_target[2] - 0.5:
            self.get_logger().info(f'altitude reached ({self.pose.z:.1f} m)')
            self.corner = 0
            self.setpoint = self.corners[0]
            self.goto('fly')
        elif self.elapsed() > 30.0:
            self.get_logger().warn('still climbing after 30 s - check the simulator')
            self.step_t0 = self.now()

    def step_fly(self):
        target = self.corners[self.corner]
        if self.distance_to(target) < REACHED:
            self.get_logger().info(f'corner {self.corner + 1}/4 reached')
            self.corner += 1
            if self.corner == len(self.corners):
                self.goto('land')
            else:
                self.setpoint = self.corners[self.corner]

    def step_land(self):
        self.call(self.cli_mode, SetMode.Request(custom_mode=self.mode_land),
                  'wait_disarm', f'set mode {self.mode_land}')

    def step_wait_disarm(self):
        self.setpoint = None
        if not self.state.armed:
            self.get_logger().info('landed and disarmed - done')
            self.done = True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--autopilot', choices=['ardupilot', 'px4'], required=True)
    args = parser.parse_args()

    rclpy.init()
    node = SquareMission(args.autopilot)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
