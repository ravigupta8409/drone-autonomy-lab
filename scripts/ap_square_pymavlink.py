#!/usr/bin/env python3
"""
ap_square_pymavlink.py - fly a 10 m square with ArduPilot SITL using raw MAVLink.

No ROS needed. This talks MAVLink directly with pymavlink, the same library
MAVProxy uses, so you can see exactly which messages make a drone fly.

Before running:
  1. Start Gazebo:   gz sim -v4 -r iris_runway.sdf
  2. Start SITL:     ap && cd ~/drone/ardupilot/ArduCopter
                     sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON \
                         --map --console
  3. Run this in a terminal where you have typed `ap`:
                     python3 ~/drone/scripts/ap_square_pymavlink.py

By default it connects to SITL's spare TCP port 5763 (SERIAL2), so MAVProxy,
QGC and MAVROS (port 5762) can stay connected at the same time.
"""
import argparse
import math
import time

from pymavlink import mavutil

ALT = 5.0       # takeoff / cruise altitude above home, metres
SIDE = 10.0     # length of each side of the square, metres
REACHED = 0.7   # how close (metres) counts as "arrived at the corner"

# SET_POSITION_TARGET_LOCAL_NED type_mask: use x/y/z only, ignore velocity,
# acceleration, yaw and yaw-rate (bits 3-8, 10, 11 set).
POSITION_ONLY = 0b110111111000


def log_statustext(msg):
    """Print autopilot text messages (pre-arm failures, mode changes, ...)."""
    if msg is not None and msg.get_type() == 'STATUSTEXT':
        print('  [autopilot] ' + msg.text)


def wait_ack(m, command, timeout=5.0):
    """Wait for the COMMAND_ACK of `command`. Returns the MAV_RESULT value or None."""
    end = time.time() + timeout
    while time.time() < end:
        msg = m.recv_match(type=['COMMAND_ACK', 'STATUSTEXT'], blocking=True, timeout=0.5)
        log_statustext(msg)
        if msg is not None and msg.get_type() == 'COMMAND_ACK' and msg.command == command:
            return msg.result
    return None


def send_command(m, command, *params):
    """Send a COMMAND_LONG with up to 7 params and return its MAV_RESULT."""
    p = list(params) + [0] * (7 - len(params))
    m.mav.command_long_send(m.target_system, m.target_component, command, 0, *p)
    return wait_ack(m, command)


def latest_local_position(m, timeout=1.0):
    """Return the newest LOCAL_POSITION_NED message (x north, y east, z down)."""
    msg = m.recv_match(type='LOCAL_POSITION_NED', blocking=True, timeout=timeout)
    return msg


def set_mode(m, name):
    mode_id = m.mode_mapping()[name]
    result = send_command(m, mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                          mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id)
    ok = result == mavutil.mavlink.MAV_RESULT_ACCEPTED
    print(f'Mode {name}: {"OK" if ok else "refused"}')
    return ok


def goto_local(m, north, east, down):
    m.mav.set_position_target_local_ned_send(
        0, m.target_system, m.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED, POSITION_ONLY,
        north, east, down,   # position (metres, NED, relative to home/EKF origin)
        0, 0, 0,             # velocity (ignored)
        0, 0, 0,             # acceleration (ignored)
        0, 0)                # yaw, yaw rate (ignored)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--conn', default='tcp:127.0.0.1:5763',
                        help='MAVLink connection string (default: %(default)s)')
    args = parser.parse_args()

    print(f'Connecting to {args.conn} ...')
    m = mavutil.mavlink_connection(args.conn)
    # Other programs (QGC, MAVROS) also send heartbeats; wait for the vehicle's own.
    while True:
        hb = m.recv_match(type='HEARTBEAT', blocking=True)
        if m.probably_vehicle_heartbeat(hb):
            m.target_system = hb.get_srcSystem()
            m.target_component = hb.get_srcComponent()
            break
    print(f'Vehicle heartbeat: system {m.target_system}, component {m.target_component}')

    # Ask for LOCAL_POSITION_NED (message id 32) at 10 Hz on this link.
    send_command(m, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                 mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 100000)

    # 1. GUIDED + arm. Retry for up to 60 s while the EKF settles after boot.
    deadline = time.time() + 60
    while True:
        if set_mode(m, 'GUIDED'):
            result = send_command(m, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            if result == mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print('Armed')
                break
            print('Arming refused (see [autopilot] messages above), retrying in 2 s')
        if time.time() > deadline:
            raise SystemExit('Could not arm within 60 s - see the MAVProxy / QGC messages')
        time.sleep(2)

    # 2. Take off. Must follow arming quickly: Copter disarms itself on the
    #    ground after DISARM_DELAY (10 s by default).
    result = send_command(m, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, ALT)
    if result != mavutil.mavlink.MAV_RESULT_ACCEPTED:
        raise SystemExit(f'Takeoff refused (MAV_RESULT {result})')
    print(f'Taking off to {ALT} m')

    start = None
    while True:
        pos = latest_local_position(m)
        if pos is None:
            continue
        if start is None:
            start = (pos.x, pos.y)
        if -pos.z >= ALT - 0.5:
            print(f'Reached {-pos.z:.1f} m')
            break

    # 3. Fly the square: north, east, south, west, relative to the takeoff point.
    sx, sy = start
    corners = [(sx + SIDE, sy), (sx + SIDE, sy + SIDE), (sx, sy + SIDE), (sx, sy)]
    for i, (n, e) in enumerate(corners, start=1):
        print(f'Corner {i}: {round(n - sx) + 0:+d} m north, {round(e - sy) + 0:+d} m east of start')
        last_sent = 0.0
        while True:
            if time.time() - last_sent > 1.0:      # resend once a second
                goto_local(m, n, e, -ALT)
                last_sent = time.time()
            pos = latest_local_position(m)
            if pos is None:
                continue
            dist = math.dist((pos.x, pos.y, pos.z), (n, e, -ALT))
            if dist < REACHED:
                print(f'  reached (error {dist:.2f} m)')
                break

    # 4. Land and wait for the automatic disarm on touchdown.
    set_mode(m, 'LAND')
    while True:
        msg = m.recv_match(type=['HEARTBEAT', 'STATUSTEXT'], blocking=True, timeout=1)
        log_statustext(msg)
        # pymavlink tracks the armed flag from the vehicle's own heartbeats
        if msg is not None and msg.get_type() == 'HEARTBEAT' and not m.motors_armed():
            print('Landed and disarmed. Done.')
            break


if __name__ == '__main__':
    main()
