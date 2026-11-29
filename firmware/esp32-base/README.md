# esp32-base — Devastator motor + IMU node

Firmware for the ESP32-S3 that owns the Devastator's actuators and inertial sensing. It holds two
bench tests, one for the IMU and one for the motors, and `base_node`, the micro-ROS node that puts the
ESP32 on the ROS 2 graph and drives the tracks (Phase 2 M3 and M4: `/cmd_vel` in, `/imu` out).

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
| Traction battery sense (100k / 47k divider) | 1 | ADC1; 8.4V full pack reads ~2.7V |
| Compute battery sense (100k / 18k divider) | 8 | ADC1; 16.8V full pack reads ~2.6V. **Not wired yet** |

Avoid: 43/44 (UART0, the micro-ROS link), 19/20 (native USB), 0/3/45/46 (strapping), 2 (IO2 LED),
48 (RGB LED), 35–37 (octal PSRAM), 38–40 (SD card).

## Ports

- **Native USB port** (`303a:1001`): the serial console, and flashing with `pio run -t upload`.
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
| Publishes | `/battery/traction` and `/battery/compute` (`sensor_msgs/BatteryState`), 1 Hz, best effort | `base_node.cpp` |
| Subscribes | `/cmd_vel` (`geometry_msgs/Twist`), best effort | `base_node.cpp` |
| ROS domain | 10, chosen by the firmware, not by the agent | `ROS_DOMAIN` |
| Transport | UART bridge port, 921600 baud | `AGENT_BAUD`, and the agent's `-b` |
| Dead man | a command older than 300 ms cuts power at once | `CMD_TIMEOUT_MS` |
| Power cap | 70% of battery voltage, 12% minimum to turn at all | `DUTY_CAP`, `DUTY_MIN` |
| Ramp | 150 %/s adding power, 600 %/s easing off | `RAMP_UP`, `RAMP_DOWN` |
| Full-power command | 0.5 m/s forward, 1.0 rad/s turning | `MAX_LINEAR`, `MAX_ANGULAR` |
| Re-arm | 500 ms of silence after a lost link | `REARM_QUIET_MS` |

**Driving.** Forward speed goes to both tracks; turn rate adds to one and takes from the other,
and a positive `angular.z` turns left. There are no encoders, so the node sets a share of battery
voltage and does not control true speed. `MAX_LINEAR` and `MAX_ANGULAR` only decide which command
means full allowed power, and are estimates until the tracks are measured in M5.

**Batteries.** There are two packs, and neither has a cutoff of its own.

| Pack | Feeds | Cells | Full | Low (3.5 V a cell) | Empty (3.3 V a cell) | Divider | Pin | Topic |
|---|---|---|---|---|---|---|---|---|
| Traction, 2500 mAh | motor driver | 2 | 8.4 V | 7.0 V | 6.6 V | 100k / 47k | GPIO1 | `/battery/traction` |
| Compute, 5000 mAh | Jetson barrel jack | 4 | 16.8 V | 14.0 V | 13.2 V | 100k / 18k | GPIO8 | `/battery/compute` |

Each divider has its large resistor at the battery end, so the wire to the logic board cannot carry
real current. The traction divider sits after the track power switch, so with the switch off that
pack is reported as not present. The compute pack reads as not present until its divider is wired.

The compute pack matters more. The Jetson keeps running until its input falls under about 9 V,
which is 2.25 V a cell on four cells, far past the point that ruins a lithium polymer pack. Keep a
balance-lead alarm on it as well, because the alarm works when the software does not.

The percentage is a rough figure from resting voltage and reads low while a pack is working. The
console prints `LOW` and `EMPTY` per pack. Nothing cuts the motors or shuts the Jetson down at low
voltage yet: that waits until each reading has been checked against a multimeter.

To calibrate a pack, measure it with a multimeter, compare with its `battery` line on the console,
and set its `trim` in the `packs` table in `base_node.cpp` to multimeter divided by console. Both
are 1.0 until then. If a divider is built from other resistors, change that pack's `divider` to
(top + bottom) / bottom. Keep the pin under 2.9 V at a full pack.

The `base-exporter` service on hyperion (`ros2_ws/base_exporter.py`) turns the two battery topics
and `/cmd_vel` into Prometheus metrics on `:9810`, which feed the three panels in the bottom row of
the Grafana dashboard. The battery panels show volts per cell, so one set of limits fits both packs.

**Stopping.** Power is cut on the ESP32 itself, with no ramp, when commands are older than
300 ms or the agent is lost. After a lost link the node stays disarmed until the commander has
been quiet for 500 ms or sends a zero command, so a control that was held through the outage
cannot start the robot the instant the link returns. The console prints `HELD` while it waits.

**Keyboard driving** from caliban, with W, A, S, D or the arrow keys:

```bash
docker compose run --rm ros2 python3 teleop_wasd.py
```

Hold a key to drive and let go to stop. Space stops at once, 1 to 5 set the speed (it starts on
3, which is 60% of the allowed power), and Ctrl-C quits. `ros2_ws/teleop_wasd.py` sends at a
steady 20 Hz while a key is down, so the tracks do not stutter. A terminal never reports a key
being released, so the node infers it from silence: a single tap drives for 0.6 s, and a held key
stops about 0.1 s after it is let go. Pass `--tap 0.8` if your keyboard waits longer than 0.6 s
before it starts repeating.

Turning runs at 40% of the forward power for the same speed key. At the 70% cap a full-power
pivot swung too far on one tap. `--turn 0.25` steers more finely and `--turn 1.0` restores the
full pivot. On speed 1 the turn asks for only 17% duty, which may hum without moving.

The stock tool still works: `docker compose run --rm ros2 ros2 run teleop_twist_keyboard
teleop_twist_keyboard`, on the keys I, J, L and comma. It sends one command per key press, so the
first press stutters: the tracks start, the dead man stops them during the keyboard's repeat
delay, then they run.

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

**Flashing on the robot.** hyperion has no PlatformIO, and the native USB port is not plugged in
once the robot is assembled. The UART bridge port can flash too, because its DTR and RTS lines
reset the board into its loader. Build on caliban, then:

```bash
scp .pio/build/base_node/firmware.bin hyperion:/tmp/fw/firmware.bin
ssh hyperion
docker stop ros2-fleet-micro-ros-agent-1          # one program per serial port
docker run --rm --device /dev/ttyACM0 -v /tmp/fw:/fw:ro --entrypoint python fleet-esptool:local \
  -m esptool --chip esp32s3 -p /dev/ttyACM0 -b 460800 write-flash 0x10000 /fw/firmware.bin
docker start ros2-fleet-micro-ros-agent-1
```

`fleet-esptool:local` is the jetson-exporter image with `pip install esptool` committed on top. It
exists only on hyperion. This writes the application alone, so it is right only when the bootloader
and partition table have not changed. Switch the track power off first: the motor pins are not
driven while the board resets.

**Build notes.**

- The first build compiles the micro-ROS client library from source and takes several minutes.
- This target pins `platform = espressif32@6.13.0`. The micro-ROS build script fails on platform
  8.0.0, which the two bench targets use. The library is pinned to a commit for the same reason.
- The build script expects PlatformIO's Python environment at `~/.platformio/penv`. A PlatformIO
  installed with `uv tool` or `pipx` has none, so link it once:
  `ln -s ~/.local/share/uv/tools/platformio ~/.platformio/penv`
- Do not name a global `link`. It collides with the POSIX `link()` function.

**Things that will bite again.**

- **Never print to the console with a plain `Serial.print` in this node.** When the native USB port
  is plugged into a computer but no program is reading it, the port's buffer fills and the print
  stalls the whole loop. The node then looks alive on the console the moment you attach to it, and
  dead on the graph the moment you detach. All console output goes through `logLine()`, which
  drops a line that does not fit.
- **An agent that restarts forgets the session.** It still answers pings, so a ping is not proof of
  a live link. The node checks with a clock sync on the session once a second.
- **After replugging the UART cable, recreate the agent container:**
  `docker compose up -d --force-recreate micro-ros-agent`. A running container keeps the old device.
- **One agent per serial port.** A second one splits the bytes and both sessions fail. A killed
  `docker compose run` can leave its container running, so check `docker ps`.
- **Never point a newer ROS2 at this graph.** caliban's native install is `lyrical`, and its `ros2`
  command line crashes the Humble agent on sight with `fastcdr NotEnoughMemoryException`. The agent
  restarts itself, then crashes again for as long as the tool is running. Use the `ros2` compose
  service for everything on domain 10.
- **A Wi-Fi hop hides the robot.** hyperion is on Wi-Fi (10.0.0.221) and the house has four radios
  on one network name. When it hopped between them the agent kept running but announced itself on
  loopback only, so caliban saw no node while hyperion still saw `/devastator_base` at 50 Hz.
  Restarting the agent brings it back. If the node vanishes again, check
  `journalctl -u wpa_supplicant | grep CTRL-EVENT-CONNECTED` on hyperion first.
- **Do not pin hyperion to one mesh radio.** It was tried with `802-11-wireless.bssid` and lasted
  40 minutes. The Orbi moved the Jetson to another radio anyway, the pin made it drop that link,
  the pinned radio refused it, and the Realtek driver then faulted (`arm-smmu ... context fault`
  and a `tx ring ext dump` in the kernel log). After that every join failed until a reboot. The
  connection now has no pin, a fixed address (`ipv4.method manual`, 10.0.0.221) so a hop does not
  re-request it, power save off, and `/etc/cron.d/wifi-rejoin` to retry when NetworkManager gives
  up. Whether the ROS link survives a hop with the fixed address is not tested yet.
- **`ssh hyperion` goes to the Wi-Fi address.** With Wi-Fi down and the cable in, use
  `ssh -o HostName=10.0.0.64 hyperion`.
- **Two USB-C sockets on the ESP32.** The agent talks over the UART one. On the native one the
  board shows up as "USB JTAG/serial debug unit" and the agent container fails to start.
- **Opening the native console can reset the board,** depending on how the program sets the DTR and
  RTS lines. The boot log shows `rst:0x15` when that happened.
- To watch every frame the agent receives: `AGENT_VERBOSITY=6 docker compose up -d --force-recreate micro-ros-agent`.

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
- 2026-11-28: `/imu` verified end to end with the agent on caliban. 50.0 Hz, 4 to 6 ms from stamp
  to arrival, unit quaternion, 9.80 m/s^2 of gravity at rest. `/cmd_vel` 30 of 30 received and the
  dead man reported quiet. The node recovers by itself after an agent restart and picks up the IMU
  if it is connected late. The BNO055 had simply not been wired the day before. Most of the day
  went on a stall caused by console prints blocking when nothing read the port, now fixed with
  `logLine()`. Not yet run with the agent on hyperion.
- 2026-11-28, later: M3 finish line met. With the agent running on hyperion, caliban sees
  `/devastator_base` and `/imu` across the LAN at 50.0 Hz with 3 to 5 ms from stamp to arrival, and
  30 of 30 `/cmd_vel` messages went the other way. Still to do on hyperion: a udev symlink
  (`/dev/devastator-mcu`) so the agent's device name survives a replug.
- 2026-11-28, M4: the tracks drive from `/cmd_vel`. Tested on blocks with `teleop_twist_keyboard` on
  caliban through the agent on hyperion. All four directions correct with no inversion. The dead
  man stopped the tracks with the key held when the agent was stopped and again when hyperion's
  ethernet was pulled. The 30% cap held against a 9.35 m/s request. The re-arm interlock held the
  tracks at 0% for 16 s after an agent restart with the key still down, then armed on release.
  Not yet driven on the floor.
- 2026-11-29: power cap raised from 30% to 70%. That is 5.9 V at a full 8.4 V pack, under the
  motors' 6 V rating. First floor driving, over Wi-Fi with the Ethernet cable out. Flashed in
  place on the robot through the UART bridge port, with no cable moved (see "Flashing on the
  robot").
- 2026-11-29: both packs' voltage on `/battery/traction` and `/battery/compute`, with the exporter
  and dashboard panels. Built, and the exporter passes its tests against fake messages, but **not
  flashed and not run on the robot**, and the compute divider is not wired. Unproven until then:
  the ADC readings, the `BatteryState` messages leaving the ESP32, and both `trim` values.
