// micro-ROS node for the Devastator base (Phase 2, milestones 3 and 4).
//
// What it does: joins the ROS 2 graph as `devastator_base`, publishes the BNO055 on /imu and the
// voltage of both battery packs on /battery/traction and /battery/compute, and drives the two
// tracks from /cmd_vel. The tracks only turn while fresh commands keep arriving.
// When they stop arriving, or the agent goes away, power is cut on the microcontroller itself,
// because this has to work when the computer above it is the thing that failed.
//
// Two serial links, one per USB-C port:
//   Serial   native USB      human-readable status, and flashing
//   Serial0  UART bridge     the micro-ROS transport to the agent
// They are split so that a reset or a reflash, which makes the native USB device vanish and
// come back, never takes the agent's serial device away with it.
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/battery_state.h>
#include <geometry_msgs/msg/twist.h>
#include "hal/usb_serial_jtag_ll.h"

constexpr int PIN_SDA = 41;
constexpr int PIN_SCL = 42;
constexpr int PIN_PWM_L = 4, PIN_DIR_L = 5;  // MDD10A PWM1, DIR1: left track
constexpr int PIN_PWM_R = 6, PIN_DIR_R = 7;  // MDD10A PWM2, DIR2: right track
constexpr int PWM_CH_L = 0, PWM_CH_R = 1;
constexpr uint32_t PWM_HZ = 20000;  // above hearing; the MDD10A accepts up to 20 kHz
constexpr uint8_t PWM_BITS = 8;     // duty 0..255
// Set true for a side whose track runs backwards on a forward command.
constexpr bool LEFT_INVERT = false;
constexpr bool RIGHT_INVERT = false;

// Drive limits. There are no encoders, so the node does not control speed. It sets a share of the
// battery voltage, and these two figures only decide which command means "full allowed power".
// They are estimates until the tracks are measured in M5.
constexpr float MAX_LINEAR = 0.5f;   // m/s on linear.x that asks for full allowed power
constexpr float MAX_ANGULAR = 1.0f;  // rad/s on angular.z that asks for a full-power pivot
constexpr float DUTY_CAP = 70.0f;    // percent of battery voltage: 5.9 V at a full 8.4 V pack, under the motors' 6 V rating
constexpr float DUTY_MIN = 12.0f;    // percent; below this the tracks do not turn at all
constexpr float RAMP_UP = 150.0f;    // percent per second when adding power
constexpr float RAMP_DOWN = 600.0f;  // percent per second when easing off under command
constexpr uint32_t DRIVE_TICK_MS = 10;
constexpr uint32_t REARM_QUIET_MS = 500;  // silence needed before driving again after a lost link

constexpr uint32_t AGENT_BAUD = 921600;  // a 50 Hz Imu stream does not fit in 115200
constexpr size_t ROS_DOMAIN = 10;        // must match ROS_DOMAIN_ID in docker-compose.yml
constexpr uint32_t IMU_PERIOD_MS = 20;   // 50 Hz; the BNO055 fuses at 100 Hz
constexpr uint32_t CMD_TIMEOUT_MS = 300; // dead man: a command older than this counts as "stop"
constexpr float DEG_TO_RAD_F = 0.017453292f;

// Battery packs. Each one reaches an ADC pin through a two-resistor divider, with the large
// resistor at the battery end so the wire to the logic board cannot carry real current.
//
//   traction  2 cells, 8.4 V full   100k / 47k into GPIO1   pin sees 2.69 V at full
//   compute   4 cells, 16.8 V full  100k / 18k into GPIO8   pin sees 2.56 V at full
//
// The traction divider sits after the track power switch, so with the switch off it reads about
// zero and the pack is reported as not present. The compute pack feeds the Jetson, which feeds
// this board, so that one reads zero only when its divider is not wired.
//
// Limits are per cell, the same for both packs. They are resting voltages: under load a pack
// sags, so it reads lower while it works and recovers when the load stops.
constexpr float CELL_FULL_V = 4.2f;
constexpr float CELL_LOW_V = 3.5f;     // head home
constexpr float CELL_EMPTY_V = 3.3f;   // stop and recharge
constexpr float BATT_PRESENT_V = 3.0f; // pack volts; below this it is switched off or not wired
constexpr uint32_t BATT_SAMPLE_MS = 20;    // one ADC read per pack per pass of this period
constexpr float BATT_SMOOTHING = 0.05f;    // share of each new sample; settles in about a second
constexpr uint32_t BATT_PERIOD_MS = 1000;  // publish at 1 Hz

struct Pack {
  const char* name;      // console label
  const char* topic;
  int pin;
  int cells;
  float divider;         // (top + bottom) / bottom
  // Trim for resistor tolerance and the ADC. Measure the pack with a multimeter, compare with the
  // console's figure, and set this to (multimeter / console). 1.0 means not yet calibrated.
  float trim;
  float designAh;
  char location[12];     // BatteryState.location; a real buffer, see below
  float volts;           // smoothed pack voltage
  bool primed;           // false until the first sample seeds the filter
  uint32_t sent;
  uint32_t failed;
  rcl_publisher_t pub;
  sensor_msgs__msg__BatteryState msg;
};

Pack packs[] = {
    {"traction", "battery/traction", 1, 2, (100.0f + 47.0f) / 47.0f, 1.0f, 2.5f, "traction"},
    {"compute", "battery/compute", 8, 4, (100.0f + 18.0f) / 18.0f, 1.0f, 5.0f, "compute"},
};

Adafruit_BNO055 bno(55, 0x28, &Wire);
bool imuOk = false;

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_publisher_t imuPub;
rcl_subscription_t cmdSub;
rcl_timer_t imuTimer;
rcl_timer_t battTimer;
rclc_executor_t executor;

sensor_msgs__msg__Imu imuMsg;
geometry_msgs__msg__Twist cmdMsg;
char frameId[] = "imu_link";
// Every string in BatteryState gets a real buffer, even the empty one. A string with no buffer
// goes out with length zero, and a valid string on the wire always carries its terminator.
char battFrameId[] = "base_link";
char battSerial[] = "";

// The agent can start after the board, restart, or have its cable pulled. The node therefore
// treats the connection as a state it keeps checking, not as something set up once in setup().
enum class Link { WaitingForAgent, AgentFound, Connected, Lost };
Link agentLink = Link::WaitingForAgent;

uint32_t imuSent = 0;
uint32_t cmdSeen = 0;
uint32_t lastCmdMs = 0;
float cmdLinear = 0.0f;
float cmdAngular = 0.0f;
bool cmdFresh = false;
// Re-arm interlock. When the agent link is lost and comes back, a commander that kept sending the
// whole time must not set the robot moving the instant the link returns. So the node stays
// disarmed until it has watched the commander go quiet, or send a zero command, while connected.
bool armed = false;
uint32_t connectedSinceMs = 0;
bool zeroSinceConnect = false;
float dutyLeft = 0.0f;   // signed percent, positive is forward, after ramping
float dutyRight = 0.0f;

// Runs on the executor every IMU_PERIOD_MS. Three short I2C reads, then one publish.
void onImuTimer(rcl_timer_t* timer, int64_t /*lastCallNs*/) {
  if (timer == nullptr || !imuOk) return;

  const imu::Quaternion q = bno.getQuat();
  const imu::Vector<3> gyro = bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);       // deg/s
  const imu::Vector<3> accel = bno.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);  // m/s^2

  // Stamp with the agent's clock, synced when the session opened, so the message lines up
  // with everything else in the graph. Before the first sync this is zero.
  const int64_t now = rmw_uros_epoch_nanos();
  imuMsg.header.stamp.sec = static_cast<int32_t>(now / 1000000000LL);
  imuMsg.header.stamp.nanosec = static_cast<uint32_t>(now % 1000000000LL);

  imuMsg.orientation.w = q.w();
  imuMsg.orientation.x = q.x();
  imuMsg.orientation.y = q.y();
  imuMsg.orientation.z = q.z();
  imuMsg.angular_velocity.x = gyro.x() * DEG_TO_RAD_F;
  imuMsg.angular_velocity.y = gyro.y() * DEG_TO_RAD_F;
  imuMsg.angular_velocity.z = gyro.z() * DEG_TO_RAD_F;
  // sensor_msgs/Imu wants the raw accelerometer, gravity included, not the gravity-free vector.
  imuMsg.linear_acceleration.x = accel.x();
  imuMsg.linear_acceleration.y = accel.y();
  imuMsg.linear_acceleration.z = accel.z();

  if (rcl_publish(&imuPub, &imuMsg, nullptr) == RCL_RET_OK) imuSent++;
}

// One ADC read per pack, folded into a running average. The read is calibrated by the chip's
// factory values and takes well under a millisecond, so it is safe while the tracks have power.
void sampleBatteries() {
  for (Pack& pack : packs) {
    const float volts = analogReadMilliVolts(pack.pin) / 1000.0f * pack.divider * pack.trim;
    if (!pack.primed) {
      pack.volts = volts;
      pack.primed = true;
    } else {
      pack.volts += BATT_SMOOTHING * (volts - pack.volts);
    }
  }
}

// Runs on the executor every BATT_PERIOD_MS, for both packs.
void onBattTimer(rcl_timer_t* timer, int64_t /*lastCallNs*/) {
  if (timer == nullptr) return;
  const int64_t now = rmw_uros_epoch_nanos();
  const uint8_t discharging = sensor_msgs__msg__BatteryState__POWER_SUPPLY_STATUS_DISCHARGING;
  const uint8_t unknown = sensor_msgs__msg__BatteryState__POWER_SUPPLY_STATUS_UNKNOWN;

  for (Pack& pack : packs) {
    if (!pack.primed) continue;
    const bool present = pack.volts >= BATT_PRESENT_V;
    const float cell = pack.volts / pack.cells;
    pack.msg.header.stamp.sec = static_cast<int32_t>(now / 1000000000LL);
    pack.msg.header.stamp.nanosec = static_cast<uint32_t>(now % 1000000000LL);
    pack.msg.present = present;
    pack.msg.voltage = pack.volts;
    pack.msg.percentage =
        present ? constrain((cell - CELL_EMPTY_V) / (CELL_FULL_V - CELL_EMPTY_V), 0.0f, 1.0f) : NAN;
    pack.msg.power_supply_status = present ? discharging : unknown;
    if (rcl_publish(&pack.pub, &pack.msg, nullptr) == RCL_RET_OK) pack.sent++;
    else pack.failed++;
  }
}

// Runs on the executor for each /cmd_vel message. Milestone 3 only records it.
void onCmdVel(const void* msgIn) {
  const auto* msg = static_cast<const geometry_msgs__msg__Twist*>(msgIn);
  cmdLinear = static_cast<float>(msg->linear.x);
  cmdAngular = static_cast<float>(msg->angular.z);
  lastCmdMs = millis();
  cmdSeen++;
  if (fabsf(cmdLinear) < 0.001f && fabsf(cmdAngular) < 0.001f) zeroSinceConnect = true;
}

bool createEntities() {
  allocator = rcl_get_default_allocator();

  // The domain is chosen by the client, not by the agent's environment. Without this the node
  // lands in domain 0 and nothing on the fleet's domain can see it.
  rcl_init_options_t options = rcl_get_zero_initialized_init_options();
  if (rcl_init_options_init(&options, allocator) != RCL_RET_OK) return false;
  bool ok = rcl_init_options_set_domain_id(&options, ROS_DOMAIN) == RCL_RET_OK &&
            rclc_support_init_with_options(&support, 0, nullptr, &options, &allocator) == RCL_RET_OK;
  rcl_init_options_fini(&options);
  if (!ok) return false;

  if (rclc_node_init_default(&node, "devastator_base", "", &support) != RCL_RET_OK) return false;

  // Best effort on both: a late IMU sample or a late velocity command is worse than a lost one.
  if (rclc_publisher_init_best_effort(&imuPub, &node,
                                      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
                                      "imu") != RCL_RET_OK)
    return false;
  for (Pack& pack : packs) {
    if (rclc_publisher_init_best_effort(&pack.pub, &node,
                                        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, BatteryState),
                                        pack.topic) != RCL_RET_OK)
      return false;
  }
  if (rclc_subscription_init_best_effort(&cmdSub, &node,
                                         ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
                                         "cmd_vel") != RCL_RET_OK)
    return false;
  if (rclc_timer_init_default(&imuTimer, &support, RCL_MS_TO_NS(IMU_PERIOD_MS), onImuTimer) !=
      RCL_RET_OK)
    return false;
  if (rclc_timer_init_default(&battTimer, &support, RCL_MS_TO_NS(BATT_PERIOD_MS), onBattTimer) !=
      RCL_RET_OK)
    return false;

  // Three handles: the two timers and the subscription.
  executor = rclc_executor_get_zero_initialized_executor();
  if (rclc_executor_init(&executor, &support.context, 3, &allocator) != RCL_RET_OK) return false;
  if (rclc_executor_add_timer(&executor, &imuTimer) != RCL_RET_OK) return false;
  if (rclc_executor_add_timer(&executor, &battTimer) != RCL_RET_OK) return false;
  if (rclc_executor_add_subscription(&executor, &cmdSub, &cmdMsg, &onCmdVel, ON_NEW_DATA) !=
      RCL_RET_OK)
    return false;

  rmw_uros_sync_session(1000);  // fetch the agent's clock for the header stamps
  return true;
}

void destroyEntities() {
  // The agent is gone, so do not wait for it to acknowledge each teardown.
  rmw_context_t* rmw = rcl_context_get_rmw_context(&support.context);
  (void)rmw_uros_set_context_entity_destroy_session_timeout(rmw, 0);

  (void)rcl_publisher_fini(&imuPub, &node);
  for (Pack& pack : packs) (void)rcl_publisher_fini(&pack.pub, &node);
  (void)rcl_subscription_fini(&cmdSub, &node);
  (void)rcl_timer_fini(&imuTimer);
  (void)rcl_timer_fini(&battTimer);
  (void)rclc_executor_fini(&executor);
  (void)rcl_node_fini(&node);
  (void)rclc_support_fini(&support);
}

const char* linkName() {
  switch (agentLink) {
    case Link::WaitingForAgent: return "waiting for agent";
    case Link::AgentFound: return "agent found";
    case Link::Connected: return "connected";
    default: return "agent lost";
  }
}

void writeTrack(int channel, int dirPin, float duty, bool invert) {
  const bool forward = (duty >= 0.0f) != invert;
  digitalWrite(dirPin, forward ? LOW : HIGH);  // direction first, then power
  ledcWrite(channel, static_cast<uint32_t>(fabsf(duty) * 255.0f / 100.0f));
}

// Cut power now. No ramp: this is the dead man's path and the stop path.
void stopTracks() {
  dutyLeft = 0.0f;
  dutyRight = 0.0f;
  ledcWrite(PWM_CH_L, 0);
  ledcWrite(PWM_CH_R, 0);
}

// A track's share of full power, -1..1, as a signed duty. Anything but zero starts at DUTY_MIN,
// since a smaller duty only makes the motor hum.
float shareToDuty(float share) {
  share = constrain(share, -1.0f, 1.0f);
  if (fabsf(share) < 0.02f) return 0.0f;
  const float duty = DUTY_MIN + (DUTY_CAP - DUTY_MIN) * fabsf(share);
  return share > 0.0f ? duty : -duty;
}

float approach(float current, float target, float dtS) {
  const bool easingOff = fabsf(target) < fabsf(current) || (target > 0.0f) != (current > 0.0f);
  const float step = (easingOff ? RAMP_DOWN : RAMP_UP) * dtS;
  if (fabsf(target - current) <= step) return target;
  return current + (target > current ? step : -step);
}

// Differential drive: forward speed goes to both tracks, turn rate adds to one and takes from
// the other. A positive angular.z turns left, so the right track speeds up.
void driveTracks(float dtS) {
  if (!cmdFresh) {
    stopTracks();
    return;
  }
  float left = cmdLinear / MAX_LINEAR - cmdAngular / MAX_ANGULAR;
  float right = cmdLinear / MAX_LINEAR + cmdAngular / MAX_ANGULAR;
  const float biggest = max(fabsf(left), fabsf(right));
  if (biggest > 1.0f) {  // keep the ratio between the tracks when one would exceed full power
    left /= biggest;
    right /= biggest;
  }
  dutyLeft = approach(dutyLeft, shareToDuty(left), dtS);
  dutyRight = approach(dutyRight, shareToDuty(right), dtS);
  writeTrack(PWM_CH_L, PIN_DIR_L, dutyLeft, LEFT_INVERT);
  writeTrack(PWM_CH_R, PIN_DIR_R, dutyRight, RIGHT_INVERT);
}

// Console output must never hold up the node. When no program on the host is reading the native
// USB port, its transmit buffer fills, and an ordinary print then stalls the whole loop: no
// pings, no publishes, and the agent session dies. This cost M3 an afternoon. So a line is
// written only if it fits in the free buffer space right now, and is dropped otherwise.
void logLine(const char* fmt, ...) {
  char line[200];
  va_list args;
  va_start(args, fmt);
  const int len = vsnprintf(line, sizeof(line) - 1, fmt, args);
  va_end(args);
  if (len <= 0) return;
  size_t n = static_cast<size_t>(len) < sizeof(line) - 1 ? static_cast<size_t>(len) : sizeof(line) - 2;
  line[n++] = '\n';
  if (Serial.availableForWrite() >= static_cast<int>(n)) {
    Serial.write(reinterpret_cast<const uint8_t*>(line), n);
  } else {
    // No room, so the line is dropped. Nudge the transmitter anyway: after a long spell with
    // nobody reading, the port otherwise stays silent even once a reader attaches.
    usb_serial_jtag_ll_txfifo_flush();
    usb_serial_jtag_ll_ena_intr_mask(USB_SERIAL_JTAG_INTR_SERIAL_IN_EMPTY);
  }
}

// The IMU may be plugged in, or its wiring fixed, after the board has started. While it is
// missing the node probes its address every couple of seconds and brings it up when it answers.
// A probe is one short I2C transaction; the slow sensor start-up only runs once it succeeds.
bool i2cAnswers(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

void tryImu() {
  const bool at28 = i2cAnswers(0x28);
  const bool at29 = i2cAnswers(0x29);
  if (at28) {
    imuOk = bno.begin();
    if (imuOk) bno.setExtCrystalUse(true);
    logLine("%s", imuOk ? "BNO055 OK at 0x28" : "0x28 answers but the BNO055 did not start");
    return;
  }
  // The bus lines rest high. A line reading 0 here is held low: a short to ground or a dead wire.
  logLine("IMU probe: nothing at 0x28%s | SDA=%d SCL=%d (both should be 1)",
                at29 ? ", but a device answers at 0x29 (ADR pin high?)" : "",
                digitalRead(PIN_SDA), digitalRead(PIN_SCL));
}

void printStatus() {
  uint8_t sys = 0, gyro = 0, accel = 0, mag = 0;
  if (imuOk) bno.getCalibration(&sys, &gyro, &accel, &mag);
  char last[40] = "";
  if (cmdSeen) snprintf(last, sizeof(last), " (last v=%.2f w=%.2f)", cmdLinear, cmdAngular);
  logLine("agent: %-17s | imu %s cal %u/%u/%u/%u sent %lu | cmd_vel %lu seen, %s%s | drive L %+.0f%% R %+.0f%%",
          linkName(), imuOk ? "ok" : "MISSING", sys, gyro, accel, mag,
          static_cast<unsigned long>(imuSent), static_cast<unsigned long>(cmdSeen),
          cmdFresh ? "FRESH" : "stale", last, dutyLeft, dutyRight);
  for (const Pack& pack : packs) {
    const float cell = pack.volts / pack.cells;
    const char* note = pack.volts < BATT_PRESENT_V ? "off or not wired"
                       : cell < CELL_EMPTY_V ? "EMPTY, stop and recharge"
                       : cell < CELL_LOW_V ? "LOW" : "ok";
    logLine("battery %-8s %.2f V (%.2f a cell) %s | sent %lu, failed %lu", pack.name, pack.volts, cell,
            note, static_cast<unsigned long>(pack.sent), static_cast<unsigned long>(pack.failed));
  }
  if (agentLink == Link::Connected && !armed) logLine("HELD: release the control to re-arm");
}

void setup() {
  // Outputs low before anything else, so the driver never sees a floating or high pin.
  for (int pin : {PIN_PWM_L, PIN_DIR_L, PIN_PWM_R, PIN_DIR_R}) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  ledcSetup(PWM_CH_L, PWM_HZ, PWM_BITS);
  ledcSetup(PWM_CH_R, PWM_HZ, PWM_BITS);
  ledcAttachPin(PIN_PWM_L, PWM_CH_L);
  ledcAttachPin(PIN_PWM_R, PWM_CH_R);
  stopTracks();

  Serial.begin(115200);
  // Not 0: this core's write loop counts a timeout down from that value, so 0 wraps around and
  // a blocked write then hangs for weeks. logLine() never blocks; this is a backstop.
  Serial.setTxTimeoutMs(10);
  delay(2000);               // give the USB console time to attach

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setTimeOut(100);  // BNO055 clock-stretches; be patient
  tryImu();

  imuMsg.header.frame_id.data = frameId;
  imuMsg.header.frame_id.size = strlen(frameId);
  imuMsg.header.frame_id.capacity = sizeof(frameId);
  // Covariances stay all zero, which the message definition reads as "unknown".

  for (Pack& pack : packs) {
    analogSetPinAttenuation(pack.pin, ADC_11db);  // full range, to about 3.1 V at the pin
    sensor_msgs__msg__BatteryState& m = pack.msg;
    m.header.frame_id.data = battFrameId;
    m.header.frame_id.size = strlen(battFrameId);
    m.header.frame_id.capacity = sizeof(battFrameId);
    m.location.data = pack.location;
    m.location.size = strlen(pack.location);
    m.location.capacity = sizeof(pack.location);
    m.serial_number.data = battSerial;
    m.serial_number.size = strlen(battSerial);
    m.serial_number.capacity = sizeof(battSerial);
    m.power_supply_technology = sensor_msgs__msg__BatteryState__POWER_SUPPLY_TECHNOLOGY_LIPO;
    m.power_supply_health = sensor_msgs__msg__BatteryState__POWER_SUPPLY_HEALTH_UNKNOWN;
    m.design_capacity = pack.designAh;
    // Not measured. The message definition asks for NaN in fields that are unknown.
    m.current = NAN;
    m.charge = NAN;
    m.capacity = NAN;
    m.temperature = NAN;
  }

  Serial0.begin(AGENT_BAUD);
  set_microros_serial_transports(Serial0);
  logLine("devastator_base: tracks stopped, capped at %.0f%% power. Waiting for the micro-ROS agent.", DUTY_CAP);
}

void loop() {
  static uint32_t lastPingMs = 0;
  static uint32_t lastStatusMs = 0;
  static uint32_t lastImuTryMs = 0;
  static uint8_t syncMisses = 0;
  static uint32_t lastDriveMs = 0;
  static uint32_t lastBattMs = 0;
  const uint32_t nowMs = millis();

  if (nowMs - lastBattMs >= BATT_SAMPLE_MS) {
    lastBattMs = nowMs;
    sampleBatteries();
  }

  switch (agentLink) {
    case Link::WaitingForAgent:
      if (nowMs - lastPingMs >= 500) {
        lastPingMs = nowMs;
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) agentLink = Link::AgentFound;
      }
      break;
    case Link::AgentFound:
      if (createEntities()) {
        agentLink = Link::Connected;
        connectedSinceMs = millis();
        zeroSinceConnect = false;
      } else {
        destroyEntities();
        agentLink = Link::WaitingForAgent;
      }
      break;
    case Link::Connected:
      // A ping is not enough here. An agent that restarted answers pings but has forgotten this
      // session, and silently drops everything sent on it. A clock sync is a request made ON the
      // session, so it only succeeds while the agent still knows us. It also keeps the header
      // stamps aligned with the agent's clock.
      if (nowMs - lastPingMs >= 1000) {
        lastPingMs = nowMs;
        syncMisses = (rmw_uros_sync_session(100) == RMW_RET_OK) ? 0 : syncMisses + 1;
        if (syncMisses >= 3) {
          syncMisses = 0;
          agentLink = Link::Lost;
        }
      }
      if (agentLink == Link::Connected) rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
      break;
    case Link::Lost:
      destroyEntities();
      agentLink = Link::WaitingForAgent;
      break;
  }

  // Re-arm interlock: disarm whenever the link is down, arm again only after silence.
  const uint32_t armNow = millis();
  if (agentLink != Link::Connected) {
    armed = false;
  } else if (!armed) {
    const bool quiet = armNow - connectedSinceMs >= REARM_QUIET_MS &&
                       (cmdSeen == 0 || armNow - lastCmdMs >= REARM_QUIET_MS);
    if (quiet || zeroSinceConnect) {
      armed = true;
      logLine("armed: commander was quiet, driving allowed");
    }
  }

  // Dead man: a command only counts while it is recent, the agent is there, and the node is armed.
  const bool fresh = armed && agentLink == Link::Connected && cmdSeen > 0 &&
                     (millis() - lastCmdMs) < CMD_TIMEOUT_MS;
  if (fresh != cmdFresh) {
    cmdFresh = fresh;
    logLine("%s", fresh ? "cmd_vel: commands arriving" : "cmd_vel: went quiet, tracks stopped");
  }

  // Runs every pass, straight after the dead man check above, so a stale command or a lost agent
  // cuts power on the next pass of the loop.
  const uint32_t driveNow = millis();
  if (!cmdFresh) {
    stopTracks();
    lastDriveMs = driveNow;
  } else if (driveNow - lastDriveMs >= DRIVE_TICK_MS) {
    driveTracks((driveNow - lastDriveMs) / 1000.0f);
    lastDriveMs = driveNow;
  }

  // Starting the IMU takes about a second, so never do it while the tracks have power.
  if (!imuOk && !cmdFresh && nowMs - lastImuTryMs >= 2000) {
    lastImuTryMs = nowMs;
    tryImu();
  }

  if (nowMs - lastStatusMs >= 1000) {
    lastStatusMs = nowMs;
    printStatus();
  }
}
