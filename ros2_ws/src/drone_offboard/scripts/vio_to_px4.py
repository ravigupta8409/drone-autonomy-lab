#!/usr/bin/env python3
"""
vio_to_px4.py - send visual odometry (RTAB-Map) to PX4's EKF2 so it can fly without GPS.

    ros2 run drone_offboard vio_to_px4.py
    ros2 run drone_offboard vio_to_px4.py --ros-args -p odom_topic:=/rtabmap/odom

Subscribes to nav_msgs/Odometry (ROS conventions) and publishes
px4_msgs/VehicleOdometry on /fmu/in/vehicle_visual_odometry.

Frames
  RTAB-Map "odom": x = forward at start, y = left, z = up      (FLU, world-fixed)
  base_link:       x = forward,          y = left, z = up      (FLU, body)
  PX4 wants:       x = forward at start, y = right, z = down   (POSE_FRAME_FRD)
                   and body FRD for attitude and velocity
Both conversions are a 180 deg turn about x: (x, y, z) -> (x, -y, -z). For the
attitude quaternion (w, x, y, z) that becomes (w, x, -y, -z).

Timestamps
  RTAB-Map runs on Gazebo time (use_sim_time), this node and PX4's timesync
  expect wall-clock time. Sending timestamp = 0 makes PX4 stamp the message
  when it arrives, and EKF2_EV_DELAY covers the processing delay.
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

LOST_COVARIANCE = 9999.0   # RTAB-Map reports this when visual odometry is lost
NAN = float('nan')


class VioToPx4(Node):
    def __init__(self):
        super().__init__('vio_to_px4')
        odom_topic = self.declare_parameter('odom_topic', '/rtabmap/odom').value
        self.min_variance = self.declare_parameter('min_variance', 0.0004).value   # (2 cm)^2

        self.pub = self.create_publisher(VehicleOdometry, '/fmu/in/vehicle_visual_odometry', 10)
        # sensor-data QoS (best effort) matches both reliable and best-effort publishers
        self.create_subscription(Odometry, odom_topic, self.on_odom, qos_profile_sensor_data)

        self.reset_counter = 0
        self.lost = False
        self.sent = 0
        self.dropped = 0
        self.create_timer(5.0, self.report)
        self.get_logger().info(f'{odom_topic} -> /fmu/in/vehicle_visual_odometry')

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        pc = msg.pose.covariance     # 6x6 row-major: x y z roll pitch yaw
        tc = msg.twist.covariance

        if pc[0] >= LOST_COVARIANCE or (q.w == 0 and q.x == 0 and q.y == 0 and q.z == 0):
            if not self.lost:
                self.get_logger().warn('visual odometry LOST - PX4 gets no vision data now')
            self.lost = True
            self.dropped += 1
            return

        if self.lost:
            # Tell EKF2 the odometry may have jumped, so it resets instead of rejecting it.
            self.reset_counter = (self.reset_counter + 1) % 256
            self.lost = False
            self.get_logger().info(f'visual odometry back (reset_counter={self.reset_counter})')

        out = VehicleOdometry()
        out.timestamp = 0          # 0 = "stamp on arrival" (see the docstring)
        out.timestamp_sample = 0

        out.pose_frame = VehicleOdometry.POSE_FRAME_FRD
        out.position = [p.x, -p.y, -p.z]
        out.q = [q.w, q.x, -q.y, -q.z]

        out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_BODY_FRD
        out.velocity = [v.x, -v.y, -v.z]
        out.angular_velocity = [NAN, NAN, NAN]

        floor = self.min_variance
        out.position_variance = [max(pc[0], floor), max(pc[7], floor), max(pc[14], floor)]
        out.orientation_variance = [max(pc[21], floor), max(pc[28], floor), max(pc[35], floor)]
        out.velocity_variance = [max(tc[0], floor), max(tc[7], floor), max(tc[14], floor)]

        out.reset_counter = self.reset_counter
        out.quality = 0
        self.pub.publish(out)
        self.sent += 1

    def report(self):
        state = 'LOST' if self.lost else 'tracking'
        self.get_logger().info(f'{state}: sent {self.sent / 5.0:.1f} Hz, dropped {self.dropped} in 5 s')
        self.sent = 0
        self.dropped = 0


def main():
    rclpy.init()
    node = VioToPx4()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
