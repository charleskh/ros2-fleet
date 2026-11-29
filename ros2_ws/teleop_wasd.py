#!/usr/bin/env python3
"""Drive the Devastator from the keyboard with W, A, S, D (or the arrow keys).

Run from the repo root on caliban:

    docker compose run --rm ros2 python3 teleop_wasd.py

Hold a key to drive, let go to stop. Space stops at once. 1 to 5 set the speed. Ctrl-C quits.
Turning runs at 40% of the forward power, because a pivot at full power swings too far on one
tap. Change it with --turn, for example --turn 0.25 for finer steering or --turn 1.0 for the lot.

Why this exists beside teleop_twist_keyboard: that tool sends one message per key press, so the
robot starts, the firmware's 300 ms dead man stops it while the keyboard waits to start repeating,
and then it runs. This node sends at a steady 20 Hz for as long as a key is down, so there is no
stutter.

A terminal never reports a key being released. It only sends the key again while it is held. So
"released" is inferred from silence:

  - After the first press nothing more arrives until the keyboard's repeat delay has passed
    (usually 0.25 to 0.5 s). The node keeps driving for TAP_HOLD so it bridges that gap. This is
    also how far a single tap moves the robot.
  - Once repeats are arriving (about 30 a second), silence longer than REPEAT_HOLD means the key
    is up, and the node stops.

The firmware is still the safety layer. It cuts power on its own when commands are older than
300 ms, whatever this program does.
"""
import argparse
import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.signals import SignalHandlerOptions

# These mirror MAX_LINEAR and MAX_ANGULAR in firmware/esp32-base/src/base_node.cpp: the commands
# that ask for full allowed power. The firmware caps the power itself (DUTY_CAP).
FULL_LINEAR = 0.5    # m/s
FULL_ANGULAR = 1.0   # rad/s, positive turns left

RATE_HZ = 20         # the dead man needs a command at least every 300 ms; this sends every 50
TAP_HOLD = 0.6       # s to keep driving after a first press, until repeats begin
REPEAT_HOLD = 0.15   # s of silence that means "key released" once repeats are arriving
REPEAT_GAP = 0.12    # s: two presses of one key closer than this are the keyboard repeating
ZEROS_AFTER_STOP = 10  # explicit stop messages sent after a release, then the node goes quiet
TURN_SHARE = 0.4     # turning uses this share of the forward power, so a tap is a small correction

SPEEDS = {"1": 0.2, "2": 0.4, "3": 0.6, "4": 0.8, "5": 1.0}
DEFAULT_SPEED = "3"

# key -> (name, forward, turn). Arrow keys arrive as the escape sequences below.
MOVES = {
    "w": ("forward", 1, 0), "\x1b[A": ("forward", 1, 0),
    "s": ("back", -1, 0), "\x1b[B": ("back", -1, 0),
    "a": ("left", 0, 1), "\x1b[D": ("left", 0, 1),
    "d": ("right", 0, -1), "\x1b[C": ("right", 0, -1),
}

HELP = """
  W forward      A turn left     1 to 5  speed
  S back         D turn right    Space   stop
  (arrow keys work too)          Ctrl-C  quit

  Hold a key to drive. Let go to stop.
"""


def read_keys(fd, timeout):
    """Return the keys typed in the last `timeout` seconds, oldest first."""
    if not select.select([fd], [], [], timeout)[0]:
        return []
    data = os.read(fd, 64).decode(errors="ignore")
    keys, i = [], 0
    while i < len(data):
        if data.startswith("\x1b[", i) and i + 2 < len(data):
            keys.append(data[i:i + 3])
            i += 3
        else:
            keys.append(data[i].lower())
            i += 1
    return keys


def main():
    parser = argparse.ArgumentParser(description="WASD keyboard driving for the Devastator.")
    parser.add_argument("--topic", default="/cmd_vel")
    parser.add_argument("--turn", type=float, default=TURN_SHARE,
                        help="turning power as a share of forward power, 0.1 to 1.0; lower turns more gently")
    parser.add_argument("--tap", type=float, default=TAP_HOLD,
                        help="seconds one tap drives for; raise it if driving stutters at the start")
    args = parser.parse_args()
    turn_share = min(1.0, max(0.1, args.turn))

    if not sys.stdin.isatty():
        sys.exit("teleop_wasd needs a keyboard: run it without -T, in a real terminal.")

    # Keep ROS from shutting itself down on Ctrl-C. Python turns Ctrl-C into KeyboardInterrupt,
    # and the cleanup below still has a live publisher to send the final stop with.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("wasd_teleop")
    pub = node.create_publisher(Twist, args.topic, 1)

    fd = sys.stdin.fileno()
    saved = termios.tcgetattr(fd)
    speed = DEFAULT_SPEED
    active = None          # the MOVES entry being driven, or None
    active_key = None
    last_press = 0.0
    repeating = False
    zeros_left = 0
    period = 1.0 / RATE_HZ

    def status():
        doing = active[0] if active else "stopped"
        sys.stdout.write(f"\r  speed {speed}/5 ({int(SPEEDS[speed] * 100)}%)   {doing:<8}")
        sys.stdout.flush()

    print(HELP)
    try:
        tty.setcbreak(fd)
        status()
        next_send = time.monotonic()
        while rclpy.ok():
            for key in read_keys(fd, max(0.0, next_send - time.monotonic())):
                now = time.monotonic()
                if key == "\x03":   # Ctrl-C on a terminal that passes it through as a character
                    raise KeyboardInterrupt
                if key in MOVES:
                    repeating = key == active_key and (now - last_press) < REPEAT_GAP
                    active, active_key, last_press = MOVES[key], key, now
                elif key in SPEEDS:
                    speed = key
                else:  # space, or any key that is not a command, stops
                    if active:
                        zeros_left = ZEROS_AFTER_STOP
                    active = active_key = None
                    repeating = False
                status()

            now = time.monotonic()
            if now < next_send:
                continue
            next_send = max(next_send + period, now)

            if active and now - last_press > (REPEAT_HOLD if repeating else args.tap):
                active = active_key = None
                repeating = False
                zeros_left = ZEROS_AFTER_STOP
                status()

            msg = Twist()
            if active:
                scale = SPEEDS[speed]
                msg.linear.x = FULL_LINEAR * scale * active[1]
                msg.angular.z = FULL_ANGULAR * scale * turn_share * active[2]
                pub.publish(msg)
            elif zeros_left:
                zeros_left -= 1
                pub.publish(msg)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, saved)
        for _ in range(5):          # leave the robot stopped, not waiting on the dead man
            pub.publish(Twist())
            time.sleep(0.02)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("\n  stopped.")


if __name__ == "__main__":
    main()
