// =============================================================================
// REVISED — Arduino Uno main controller
//
// Corrects the defects of firmware/as_built_2024 found in the post-project review
// (docs/engineering_review.md). Behaviour is specified and unit-tested by the
// Python model sim/controller_model.py::revised_step — keep the two in sync.
//
// STATUS: logic verified against the Python model's tests only. The physical
// robot was handed over to the university in 2024, so this revision has NOT
// been run on hardware.
//
// Serial protocol (newline-terminated ASCII, from the ESP8266 bridge):
//   "SL <km/h>"    speed limit, 10..120 (the detected sign value, not PWM)
//   "Red Light"    latch a stop until "Green Light"
//   "Green Light"  release the red-light latch
//   "Stop"         stop for STOP_DWELL_MS, then continue
//   "HB"           heartbeat from the vision PC (the PC also re-sends the
//                  confirmed sign every 500 ms while it stays in view)
//
// Mode priority (highest first):
//   LINK_LOST > OBSTACLE > RED_LIGHT > STOP_SIGN > NO_SPEED > FOLLOW_LINE
// =============================================================================

// ---- Pins (unchanged from the 2024 wiring, docs/figures/wiring_fritzing.jpg)
#define TRIG_PIN 8
#define ECHO_PIN 13
#define LEFT_MOTOR_EN 10
#define LEFT_MOTOR_IN1 6
#define LEFT_MOTOR_IN2 7
#define LEFT_IR_PIN 12
#define RIGHT_MOTOR_EN 9
#define RIGHT_MOTOR_IN1 4
#define RIGHT_MOTOR_IN2 5
#define RIGHT_IR_PIN 11

// ---- Tuning constants (same names as sim/controller_model.py)
#define SPEED_LIMIT_MIN 10
#define SPEED_LIMIT_MAX 120
#define PWM_MIN_MOVING 70      // lowest duty that moves the robot (2024 value)
#define PWM_MAX 255
#define MOTOR_BALANCE 1.19f    // left/right speed ratio; left motor is weaker
#define PWM_BASE_MAX 214       // floor(PWM_MAX / MOTOR_BALANCE): boosted left stays <= 255
#define OBSTACLE_STOP_CM 10.0f
#define OBSTACLE_CLEAR_CM 15.0f
#define ECHO_TIMEOUT_US 25000UL  // ~4 m range; also bounds the loop period
#define STOP_DWELL_MS 3000UL
#define STOP_COOLDOWN_MS 5000UL
#define LINK_TIMEOUT_MS 1500UL
#define NO_ECHO_CLEAR_COUNT 10  // silent readings in a row that release an obstacle
#define SPEED_MAX_DIGITS 3
#define LINE_BUF_LEN 32

enum Mode { LINK_LOST, OBSTACLE, RED_LIGHT, STOP_SIGN, NO_SPEED, FOLLOW_LINE };
const char* MODE_NAMES[] = {"LINK_LOST", "OBSTACLE", "RED_LIGHT",
                            "STOP_SIGN", "NO_SPEED", "FOLLOW_LINE"};

// ---- State
int basePwm = -1;  // right-motor PWM; -1 until the first valid speed limit
bool redHold = false;
bool obstacle = false;
uint8_t noEchoCount = 0;
bool stopTriggered = false;
unsigned long stopStartMs = 0;
bool hasRx = false;
unsigned long lastRxMs = 0;
Mode lastMode = LINK_LOST;

char lineBuf[LINE_BUF_LEN];
uint8_t lineLen = 0;
bool discarding = false;  // inside an overlong line: drop it up to the newline

int roundHalfUp(float x) { return (int)(x + 0.5f); }

// Weaker left motor gets more duty so both wheels turn at about the same speed.
int balanceLeft(int basePwmValue) {
  return min(PWM_MAX, roundHalfUp(basePwmValue * MOTOR_BALANCE));
}

int speedLimitToPwm(long limit) {
  if (limit < SPEED_LIMIT_MIN || limit > SPEED_LIMIT_MAX) return -1;
  float span = (float)(PWM_BASE_MAX - PWM_MIN_MOVING) / (SPEED_LIMIT_MAX - SPEED_LIMIT_MIN);
  return roundHalfUp(PWM_MIN_MOVING + (limit - SPEED_LIMIT_MIN) * span);
}

// 1..SPEED_MAX_DIGITS ASCII digits and nothing else.
bool isShortNumber(const char* s) {
  size_t n = 0;
  for (; *s; ++s, ++n) {
    if (*s < '0' || *s > '9' || n >= SPEED_MAX_DIGITS) return false;
  }
  return n > 0;
}

void markRx(unsigned long now) {
  hasRx = true;
  lastRxMs = now;
}

// Invalid or unknown lines are ignored and do NOT refresh the link watchdog.
void applyLine(const char* data, unsigned long now) {
  if (strncmp(data, "SL ", 3) == 0) {
    const char* payload = data + 3;
    while (*payload == ' ') payload++;
    if (!isShortNumber(payload)) return;
    int pwm = speedLimitToPwm(atol(payload));
    if (pwm < 0) return;
    basePwm = pwm;
    markRx(now);
  } else if (strcmp(data, "Red Light") == 0) {
    redHold = true;
    markRx(now);
  } else if (strcmp(data, "Green Light") == 0) {
    redHold = false;
    markRx(now);
  } else if (strcmp(data, "Stop") == 0) {
    bool inCooldown = stopTriggered &&
                      (now - stopStartMs < STOP_DWELL_MS + STOP_COOLDOWN_MS);
    if (!inCooldown) {
      stopTriggered = true;
      stopStartMs = now;
    }
    markRx(now);
  } else if (strcmp(data, "HB") == 0) {
    markRx(now);
  }
}

void trimInPlace(char* s) {
  size_t n = strlen(s);
  while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\r' || s[n - 1] == '\t')) s[--n] = '\0';
  size_t start = 0;
  while (s[start] == ' ' || s[start] == '\t') start++;
  if (start > 0) memmove(s, s + start, n - start + 1);
}

void readSerialLines(unsigned long now) {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      if (!discarding) {
        lineBuf[lineLen] = '\0';
        trimInPlace(lineBuf);
        applyLine(lineBuf, now);
      }
      lineLen = 0;
      discarding = false;
    } else if (discarding) {
      // skip the rest of an overlong line
    } else if (lineLen < LINE_BUF_LEN - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineLen = 0;  // overlong line: drop all of it, not just its head
      discarding = true;
    }
  }
}

// Returns distance in cm, or a negative value when no echo was received.
float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long duration = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);
  if (duration == 0) return -1.0f;
  return duration * 0.0343f / 2.0f;
}

// Fail-safe: the HC-SR04 also gives no echo for very close, soft or angled
// objects and for a broken wire, so silence alone releases a latched obstacle
// only after NO_ECHO_CLEAR_COUNT readings in a row.
void updateObstacle(float distanceCm) {
  if (distanceCm < 0.0f) {  // no echo
    if (noEchoCount < 255) noEchoCount++;
    if (obstacle && noEchoCount >= NO_ECHO_CLEAR_COUNT) obstacle = false;
    return;
  }
  noEchoCount = 0;
  if (distanceCm <= OBSTACLE_STOP_CM) {
    obstacle = true;
  } else if (obstacle && distanceCm > OBSTACLE_CLEAR_CM) {
    obstacle = false;
  }
}

Mode selectMode(unsigned long now) {
  if (!hasRx || now - lastRxMs > LINK_TIMEOUT_MS) return LINK_LOST;
  if (obstacle) return OBSTACLE;
  if (redHold) return RED_LIGHT;
  if (stopTriggered && now - stopStartMs < STOP_DWELL_MS) return STOP_SIGN;
  if (basePwm < 0) return NO_SPEED;
  return FOLLOW_LINE;
}

void driveMotor(int en, int in1, int in2, int pwm) {
  pwm = constrain(pwm, 0, PWM_MAX);
  digitalWrite(in1, HIGH);  // forward only; pwm == 0 means coast
  digitalWrite(in2, LOW);
  analogWrite(en, pwm);
}

void setMotors(int left, int right) {
  driveMotor(LEFT_MOTOR_EN, LEFT_MOTOR_IN1, LEFT_MOTOR_IN2, left);
  driveMotor(RIGHT_MOTOR_EN, RIGHT_MOTOR_IN1, RIGHT_MOTOR_IN2, right);
}

// IR: HIGH = sensor over the black line, LOW = white background.
void followLine() {
  bool leftOnLine = digitalRead(LEFT_IR_PIN) == HIGH;
  bool rightOnLine = digitalRead(RIGHT_IR_PIN) == HIGH;
  int leftPwm = balanceLeft(basePwm);

  if (leftOnLine && rightOnLine) {
    setMotors(0, 0);  // both on black: stop marker / junction
  } else if (leftOnLine) {
    setMotors(0, basePwm);  // line drifted left -> pivot left
  } else if (rightOnLine) {
    setMotors(leftPwm, 0);  // line drifted right -> pivot right
  } else {
    setMotors(leftPwm, basePwm);
  }
}

void setup() {
  pinMode(LEFT_IR_PIN, INPUT);
  pinMode(RIGHT_IR_PIN, INPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(LEFT_MOTOR_EN, OUTPUT);
  pinMode(LEFT_MOTOR_IN1, OUTPUT);
  pinMode(LEFT_MOTOR_IN2, OUTPUT);
  pinMode(RIGHT_MOTOR_EN, OUTPUT);
  pinMode(RIGHT_MOTOR_IN1, OUTPUT);
  pinMode(RIGHT_MOTOR_IN2, OUTPUT);
  setMotors(0, 0);
  Serial.begin(115200);
}

void loop() {
  unsigned long now = millis();
  readSerialLines(now);
  updateObstacle(readDistanceCm());

  Mode mode = selectMode(now);
  if (mode == FOLLOW_LINE) {
    followLine();
  } else {
    setMotors(0, 0);
  }

  if (mode != lastMode) {  // log transitions only (the ESP ignores this text)
    Serial.print("MODE ");
    Serial.println(MODE_NAMES[mode]);
    lastMode = mode;
  }
}
