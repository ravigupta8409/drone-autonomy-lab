#!/usr/bin/env python3
"""
ap_circle.py - fly a circle with ArduPilot SITL in GUIDED mode using raw MAVLink.

Every setpoint carries position + velocity, and by default also the centripetal
acceleration (v^2 / r, pointing at the centre). With only position the
controller has to "discover" the curve from its own error, so the drone cuts
inside the circle. Run it both ways and compare the radius error printed at
the end:

  python3 ~/drone/scripts/ap_circle.py              # with acceleration feed-forward
  python3 ~/drone/scripts/ap_circle.py --no-accel   # position + velocity only

Before running (same as ap_square_pymavlink.py):
  1. Start Gazebo:   gz sim -v4 -r iris_runway.sdf
  2. Start SITL:     ap && cd ~/drone/ardupilot/ArduCopter
                     sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON \
                         --map --console
  3. Run this in a terminal where you have typed `ap`.

It connects to SITL's spare TCP port 5763 (SERIAL2), so MAVProxy, QGC and
MAVROS can stay connected. The timing uses the wall clock, so keep SITL at
normal speed (no --speedup).
"""
import argparse
import math
import time

from pymavlink import mavutil

REACHED = 0.5     # metres: close enough to the circle's start point
SEND_HZ = 20.0    # setpoint rate during the circle
RAMP_S = 3.0      # seconds to build up from hover to full circle speed

# SET_POSITION_TARGET_LOCAL_NED type_mask: a set bit means "ignore this field".
IGNORE_VEL = 0b000000111000       # vx, vy, vz
IGNORE_ACCEL = 0b000111000000     # ax, ay, az
IGNORE_YAW_RATE = 0b100000000000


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


def set_mode(m, name):
    mode_id = m.mode_mapping()[name]
    result = send_command(m, mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                          mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id)
    ok = result == mavutil.mavlink.MAV_RESULT_ACCEPTED
    print(f'Mode {name}: {"OK" if ok else "refused"}')
    return ok


def drain(m, newest):
    """Read every waiting message; return the newest LOCAL_POSITION_NED (or `newest`)."""
    while True:
        msg = m.recv_match(blocking=False)
        if msg is None:
            return newest
        if msg.get_type() == 'LOCAL_POSITION_NED':
            newest = msg
        else:
            log_statustext(msg)


def send_target(m, pos, vel=None, acc=None, yaw=0.0):
    """SET_POSITION_TARGET_LOCAL_NED with position, optional velocity/acceleration, and yaw."""
    mask = IGNORE_YAW_RATE
    if vel is None:
        mask |= IGNORE_VEL
        vel = (0, 0, 0)
    if acc is None:
        mask |= IGNORE_ACCEL
        acc = (0, 0, 0)
    m.mav.set_position_target_local_ned_send(
        0, m.target_system, m.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED, mask,
        *pos,          # north, east, down (metres from the EKF origin)
        *vel,          # m/s
        *acc,          # m/s^2
        yaw, 0)        # yaw (rad, 0 = north), yaw rate (ignored)


def circle_point(t, center, radius, omega_max):
    """Position, velocity, acceleration and yaw at time t on the circle.

    The angular speed ramps up linearly over RAMP_S seconds so the drone is not
    asked to jump from hover to full speed. Angle 0 is due north of the centre,
    and the angle grows towards east (clockwise seen from above).
    """
    if t < RAMP_S:
        omega = omega_max * t / RAMP_S
        theta = omega_max * t * t / (2 * RAMP_S)
        omega_dot = omega_max / RAMP_S
    else:
        omega = omega_max
        theta = omega_max * (t - RAMP_S / 2)
        omega_dot = 0.0
    c, s = math.cos(theta), math.sin(theta)
    pos = (center[0] + radius * c, center[1] + radius * s)
    vel = (-radius * omega * s, radius * omega * c)
    # centripetal part (towards the centre) + tangential part (while ramping up)
    acc = (-radius * omega ** 2 * c - radius * omega_dot * s,
           -radius * omega ** 2 * s + radius * omega_dot * c)
    yaw = math.atan2(vel[1], vel[0]) if omega > 0 else math.pi / 2   # face the way we fly
    return theta, pos, vel, acc, yaw


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--conn', default='tcp:127.0.0.1:5763',
                        help='MAVLink connection string (default: %(default)s)')
    parser.add_argument('--radius', type=float, default=5.0, help='metres (default: %(default)s)')
    parser.add_argument('--speed', type=float, default=2.0, help='m/s along the circle (default: %(default)s)')
    parser.add_argument('--laps', type=float, default=2.0, help='(default: %(default)s)')
    parser.add_argument('--alt', type=float, default=5.0, help='metres above home (default: %(default)s)')
    parser.add_argument('--no-accel', action='store_true',
                        help='send position + velocity only, no acceleration feed-forward')
    args = parser.parse_args()

    print(f'Connecting to {args.conn} ...')
    m = mavutil.mavlink_connection(args.conn)
    while True:
        hb = m.recv_match(type='HEARTBEAT', blocking=True)
        if m.probably_vehicle_heartbeat(hb):
            m.target_system = hb.get_srcSystem()
            m.target_component = hb.get_srcComponent()
            break
    print(f'Vehicle heartbeat: system {m.target_system}, component {m.target_component}')

    # LOCAL_POSITION_NED at 20 Hz on this link, for tracking and the error statistics.
    send_command(m, mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                 mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 50000)

    # 1. GUIDED + arm, retrying while the EKF settles after boot.
    deadline = time.time() + 60
    while True:
        if set_mode(m, 'GUIDED'):
            if send_command(m, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1) == \
                    mavutil.mavlink.MAV_RESULT_ACCEPTED:
                print('Armed')
                break
            print('Arming refused (see [autopilot] messages above), retrying in 2 s')
        if time.time() > deadline:
            raise SystemExit('Could not arm within 60 s - see the MAVProxy / QGC messages')
        time.sleep(2)

    # 2. Take off straight away (Copter disarms on the ground after DISARM_DELAY).
    if send_command(m, mavutil.mavlink.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, args.alt) != \
            mavutil.mavlink.MAV_RESULT_ACCEPTED:
        raise SystemExit('Takeoff refused')
    print(f'Taking off to {args.alt} m')
    pos = None
    while pos is None or -pos.z < args.alt - 0.5:
        pos = drain(m, pos)
        time.sleep(0.05)
    center = (pos.x, pos.y)          # circle around the take-off point
    down = -args.alt
    print(f'Reached {-pos.z:.1f} m')

    # 3. Fly to the circle's start point, due north of the centre.
    start = (center[0] + args.radius, center[1])
    print(f'Flying to the start point {args.radius:.0f} m north')
    last_sent = 0.0
    while True:
        if time.time() - last_sent > 0.5:
            send_target(m, (*start, down), yaw=math.pi / 2)
            last_sent = time.time()
        pos = drain(m, pos)
        if math.dist((pos.x, pos.y, pos.z), (*start, down)) < REACHED:
            break
        time.sleep(0.05)
    time.sleep(2)   # let it settle; the next targets start from zero speed anyway

    # 4. The circle.
    omega = args.speed / args.radius
    total_theta = 2 * math.pi * args.laps
    feedforward = 'position + velocity' + ('' if args.no_accel else ' + acceleration')
    print(f'Circle: r={args.radius} m, v={args.speed} m/s, {args.laps} laps, {feedforward}')
    errors = []
    last_stamp = None
    t0 = time.monotonic()
    while True:
        t = time.monotonic() - t0
        theta, p, v, a, yaw = circle_point(t, center, args.radius, omega)
        if theta >= total_theta:
            break
        send_target(m, (*p, down), vel=(*v, 0), acc=None if args.no_accel else (*a, 0), yaw=yaw)
        pos = drain(m, pos)
        # Skip the first quarter lap (speed ramp) and count each position report once.
        if theta > math.pi / 2 and pos.time_boot_ms != last_stamp:
            last_stamp = pos.time_boot_ms
            errors.append(math.hypot(pos.x - center[0], pos.y - center[1]) - args.radius)
        time.sleep(1.0 / SEND_HZ)

    # 5. Results, then hold for a moment and land.
    if errors:
        rms = math.sqrt(sum(e * e for e in errors) / len(errors))
        print(f'Radius error over {len(errors)} samples: mean {sum(errors) / len(errors):+.2f} m '
              f'(negative = inside the circle), RMS {rms:.2f} m, '
              f'worst {max(errors, key=abs):+.2f} m')
    hold_until = time.time() + 2
    while time.time() < hold_until:
        send_target(m, (pos.x, pos.y, down), yaw=yaw)
        pos = drain(m, pos)
        time.sleep(0.1)
    set_mode(m, 'LAND')
    while True:
        msg = m.recv_match(type=['HEARTBEAT', 'STATUSTEXT'], blocking=True, timeout=1)
        log_statustext(msg)
        if msg is not None and msg.get_type() == 'HEARTBEAT' and not m.motors_armed():
            print('Landed and disarmed. Done.')
            break


if __name__ == '__main__':
    main()
