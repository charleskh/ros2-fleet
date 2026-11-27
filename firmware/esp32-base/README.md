# esp32-base — Devastator motor + IMU node

Firmware for the ESP32-S3 that owns the Devastator's actuators and inertial sensing. It holds two
bench tests, one for the IMU and one for the motors, and `base_node`, the micro-ROS node that puts the
ESP32 on the ROS 2 graph (Phase 2 M3: `/cmd_vel` in, `/imu` out, motors still held off).

## Hardware

- **MCU:** Freenove ESP32-S3-WROOM (N8R8), onboard camera removed. Plugs into female sockets on the
  logic perfboard, so the dev board itself is never soldered.
- **IMU:** Adafruit BNO055 (on-chip sensor fusion), I2C at 0x28, on its own chassis pad via a short
  twisted cable.
- **Motor driver:** Cytron MDD10A (Rev2.0, 3.3V logic), sign-magnitude PWM + DIR per channel, bolted
  to the chassis with its own terminals. Chosen because the motors measure 2.1Ω (≈ 3.5–4A stall at a
  full 2S pack); the SparkFun TB6612FNG (1.2A continuous) it replaced is now a bench spare.
- **Encoders:** none (the stock motors have two terminals only).
- **Power:** the ESP32 is powered **only** from the Jetson's USB (no buck converter, so no 5V
  back-feed). The firmware dead-man timer stops the motors when commands stop. **To verify on
  arrival:** that the motors stay still with the ESP32 unpowered or its PWM pins floating. If not,
  add 10k pull-downs on PWM1/PWM2.

## Pin map

| Function | GPIO | Notes |
|---|---|---|
| MDD10A PWM1, DIR1 (left track) | 4, 5 | adjacent on one header row |
| MDD10A PWM2, DIR2 (right track) | 6, 7 | adjacent; MDD10A GND to ESP32 GND |
| BNO055 SDA, SCL | 41, 42 | adjacent, bottom row |
| Battery sense (100k / 47k divider) | 1 | ADC1; 8.4V full pack reads ~2.7V |

Avoid: 43/44 (UART0, the micro-ROS link), 19/20 (native USB), 0/3/45/46 (strapping), 2 (IO2 LED),
48 (RGB LED), 35–37 (octal PSRAM), 38–40 (SD card).

## Ports

- **Native USB port** (`303a:1001`): flashing and the serial console. Used by this firmware.
- **UART bridge port:** reserved for the micro-ROS transport to hyperion. It stays enumerated
  across MCU resets, which native USB does not.

## Build and flash

```bash
pio run -e motor_test -t upload   # motor bench test (the default target)
pio run -e imu_test -t upload     # BNO055 bench test
pio run -e base_node -t upload    # micro-ROS node (see below)
pio device monitor                # serial console, 115200
```

The motor test idles at power-up. Keys on the console: `l` left track, `r` right track, `b` both,
`+` and `-` change duty (10 to 60%), and any key during a run stops both tracks. Each run is forward
2s, stop 1s, reverse 2s. Flash with the motor switch off, and test with the robot on blocks.

Linux needs serial access: add yourself to `dialout`, or a scoped udev rule such as
`SUBSYSTEM=="tty", ATTRS{idVendor}=="303a", OWNER="<user>", GROUP="dialout", MODE="0660"`.

## micro-ROS node (`base_node`)

The ESP32 does not run full ROS 2. It runs micro-ROS, which speaks a compact serial protocol to a
**micro-ROS agent** on the computer it is plugged into. The agent creates the real ROS 2 node on the
ESP32's behalf, so the rest of the graph sees `/devastator_base` like any other node.

| Setting | Value | Where |
|---|---|---|
| Node name | `devastator_base` | `base_node.cpp` |
| Publishes | `/imu` (`sensor_msgs/Imu`), 50 Hz, best effort | `base_node.cpp` |
| Subscribes | `/cmd_vel` (`geometry_msgs/Twist`), best effort | `base_node.cpp` |
| ROS domain | 10, chosen by the firmware, not by the agent | `ROS_DOMAIN` |
| Transport | UART bridge port, 921600 baud | `AGENT_BAUD`, and the agent's `-b` |
| Dead man | a command older than 300 ms counts as stop | `CMD_TIMEOUT_MS` |

In M3 the motor pins are held low for the whole program. A `/cmd_vel` message is recorded and
reported on the console, and nothing moves. Driving the tracks is M4.

**Run the agent** on the host that has the UART bridge port plugged in, from the repo root:

```bash
MCU_PORT=/dev/serial/by-id/usb-1a86_USB_Single_Serial_<serial>-if00 docker compose up -d micro-ros-agent
docker compose run --rm -T ros2 ros2 node list     # expect /devastator_base
```

**Status console** on the native USB port, one line a second:

```
agent: connected         | imu ok cal 3/3/3/3 sent 1200 | cmd_vel 44 seen, stale (last v=0.25 w=-0.50)
```

The node keeps checking the agent and rebuilds its ROS entities when the agent comes back, so the
agent and the board can start in either order.

**Build notes.**

- The first build compiles the micro-ROS client library from source and takes several minutes.
- This target pins `platform = espressif32@6.13.0`. The micro-ROS build script fails on platform
  8.0.0, which the two bench targets use. The library is pinned to a commit for the same reason.
- The build script expects PlatformIO's Python environment at `~/.platformio/penv`. A PlatformIO
  installed with `uv tool` or `pipx` has none, so link it once:
  `ln -s ~/.local/share/uv/tools/platformio ~/.platformio/penv`
- Do not name a global `link`. It collides with the POSIX `link()` function.

## Status

- 2026-11-15: BNO055 verified end to end. Fused heading/roll/pitch track motion, magnetometer
  calibrates to 3 with a figure-8, under 0.15° drift at rest over 70s. Calibration offsets are not
  yet persisted (the BNO055 forgets them at power-off); that lands with the micro-ROS node.
- 2026-11-22: motor test passed on the bench. Each track and both together run forward and reverse
  at 30% duty through the MDD10A, with the directions correct on both sides and no inversion.
  Current under load is not yet measured.
- 2026-11-27: `base_node` joins the graph. With the agent on caliban, `/devastator_base` shows in
  `ros2 node list` in domain 10 with `/imu` and `/cmd_vel`. A 10 Hz `/cmd_vel` test was received
  message for message, and the dead man reported quiet 300 ms after the last one. `/imu` is NOT yet
  verified: the BNO055 did not answer on I2C that day, with `imu_test` finding an empty bus too,
  so it is a wiring fault and not this firmware. Not yet run with the agent on hyperion.
