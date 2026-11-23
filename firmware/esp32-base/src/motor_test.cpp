// Bench motor test for the Cytron MDD10A (sign-magnitude: PWM sets speed, DIR sets direction).
// Nothing moves at power-up. A key on the serial console starts a short timed sequence, and
// any other key stops both tracks at once. Run it with the robot on blocks.
#include <Arduino.h>

constexpr int PIN_PWM_L = 4;
constexpr int PIN_DIR_L = 5;
constexpr int PIN_PWM_R = 6;
constexpr int PIN_DIR_R = 7;

constexpr uint32_t PWM_HZ = 20000;  // above hearing; the MDD10A accepts up to 20 kHz
constexpr uint8_t PWM_BITS = 8;     // duty 0..255

constexpr int DUTY_MIN = 10;   // percent
constexpr int DUTY_MAX = 60;   // bring-up cap; 100% is not available on purpose
constexpr int DUTY_STEP = 10;

// Set true for a side whose track runs backwards when the console says "forward".
constexpr bool LEFT_INVERT = false;
constexpr bool RIGHT_INVERT = false;

struct Step {
  int8_t left;    // -1 reverse, 0 stop, +1 forward
  int8_t right;
  uint16_t ms;
};

const Step SEQ_LEFT[] = {{+1, 0, 2000}, {0, 0, 1000}, {-1, 0, 2000}};
const Step SEQ_RIGHT[] = {{0, +1, 2000}, {0, 0, 1000}, {0, -1, 2000}};
const Step SEQ_BOTH[] = {{+1, +1, 2000}, {0, 0, 1000}, {-1, -1, 2000}};

const Step* seq = nullptr;
size_t seqLen = 0;
size_t seqIdx = 0;
uint32_t stepStart = 0;
int dutyPct = 30;

void pwmAttach(int pin) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(pin, PWM_HZ, PWM_BITS);
#else
  static uint8_t nextChannel = 0;
  ledcSetup(nextChannel, PWM_HZ, PWM_BITS);
  ledcAttachPin(pin, nextChannel++);
#endif
}

void pwmWrite(int pin, uint32_t duty) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(pin, duty);
#else
  ledcWrite(pin == PIN_PWM_L ? 0 : 1, duty);
#endif
}

void driveSide(int pwmPin, int dirPin, int8_t cmd, bool invert) {
  if (cmd == 0) {
    pwmWrite(pwmPin, 0);
    return;
  }
  const bool forward = (cmd > 0) != invert;
  digitalWrite(dirPin, forward ? LOW : HIGH);  // direction first, then power
  pwmWrite(pwmPin, (255u * dutyPct) / 100u);
}

void drive(int8_t left, int8_t right) {
  driveSide(PIN_PWM_L, PIN_DIR_L, left, LEFT_INVERT);
  driveSide(PIN_PWM_R, PIN_DIR_R, right, RIGHT_INVERT);
}

const char* word(int8_t cmd) { return cmd > 0 ? "forward" : cmd < 0 ? "reverse" : "stop"; }

void applyStep() {
  const Step& s = seq[seqIdx];
  drive(s.left, s.right);
  stepStart = millis();
  Serial.printf("  left %-7s right %-7s for %u ms at %d%% duty\n", word(s.left), word(s.right), s.ms,
                dutyPct);
}

void stopAll(const char* why) {
  drive(0, 0);
  seq = nullptr;
  Serial.printf("STOP (%s)\n", why);
}

void start(const Step* s, size_t n, const char* name) {
  seq = s;
  seqLen = n;
  seqIdx = 0;
  Serial.printf("RUN %s\n", name);
  applyStep();
}

void help() {
  Serial.println("motor test: l = left track, r = right track, b = both, + / - = duty,");
  Serial.printf("            any other key = stop. Duty now %d%% (range %d to %d).\n", dutyPct, DUTY_MIN,
                DUTY_MAX);
}

void setup() {
  // Outputs low before anything else, so the driver never sees a floating or high PWM pin.
  for (int pin : {PIN_PWM_L, PIN_DIR_L, PIN_PWM_R, PIN_DIR_R}) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
  }
  pwmAttach(PIN_PWM_L);
  pwmAttach(PIN_PWM_R);
  drive(0, 0);
  Serial.begin(115200);
  delay(2000);  // give the USB console time to attach
  help();
}

void loop() {
  if (Serial.available()) {
    const char c = Serial.read();
    if (c == '\r' || c == '\n') {
      // ignore line endings so a terminal that sends them does not stop a run
    } else if (seq != nullptr) {
      stopAll("key pressed");
    } else if (c == 'l') {
      start(SEQ_LEFT, 3, "left track");
    } else if (c == 'r') {
      start(SEQ_RIGHT, 3, "right track");
    } else if (c == 'b') {
      start(SEQ_BOTH, 3, "both tracks");
    } else if (c == '+' || c == '-') {
      dutyPct = constrain(dutyPct + (c == '+' ? DUTY_STEP : -DUTY_STEP), DUTY_MIN, DUTY_MAX);
      Serial.printf("duty %d%%\n", dutyPct);
    } else {
      help();
    }
  }
  if (seq != nullptr && millis() - stepStart >= seq[seqIdx].ms) {
    if (++seqIdx >= seqLen) {
      stopAll("sequence done");
    } else {
      applyStep();
    }
  }
}
