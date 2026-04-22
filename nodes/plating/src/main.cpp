#include <Arduino.h>
#include <Wire.h>
#include <util/atomic.h>  // ATOMIC_BLOCK for safe 16-bit reads on AVR

// Plater node — I2C slave at 0x43
// Motor 1 (arm): PUL→D7,  DIR→D8,  ENA→D4   (ENA active-LOW)
// Motor 2 (pan): PUL→D13, DIR→D12, ENA→D11  (ENA active-LOW)
// DC relay:      S3→D3   (LOW = relay ON)

// ── Pin assignments ─────────────────────────────────────────
static constexpr uint8_t M1_STEP  =  7;
static constexpr uint8_t M1_DIR   =  8;
static constexpr uint8_t M1_ENA   =  4;

static constexpr uint8_t M2_STEP  = 13;
static constexpr uint8_t M2_DIR   = 12;
static constexpr uint8_t M2_ENA   = 11;

static constexpr uint8_t PIN_RELAY =  3;  // active-LOW relay

// ── Motion constants ────────────────────────────────────────
static constexpr uint16_t MICROSTEPPING   = 16;
static constexpr uint16_t MOTOR_STEPS_REV = 200;
static constexpr float    GEAR_RATIO      = 1.0f;
static constexpr float    STEPS_PER_DEG   = MOTOR_STEPS_REV * MICROSTEPPING * GEAR_RATIO / 360.0f;
static constexpr float    MAX_SPEED_DEG   = 60.0f;
static constexpr uint32_t STEP_HALF_US    = (uint32_t)(500000.0f / (MAX_SPEED_DEG * STEPS_PER_DEG));

// ── I2C register map ────────────────────────────────────────
static constexpr uint8_t I2C_ADDRESS   = 0x43;

// Read registers
static constexpr uint8_t REG_M1_POS_HI = 0x00;  // arm position hi (snapshot on read)
static constexpr uint8_t REG_M1_POS_LO = 0x01;  // arm position lo (from same snapshot)
static constexpr uint8_t REG_M2_POS_HI = 0x02;  // pan position hi (snapshot on read)
static constexpr uint8_t REG_M2_POS_LO = 0x03;  // pan position lo (from same snapshot)
static constexpr uint8_t REG_STATUS    = 0x04;  // bit0=M1 busy, bit1=M2 busy

// Write registers
static constexpr uint8_t REG_CMD       = 0x10;  // command byte
static constexpr uint8_t REG_SET_M1_HI = 0x11;  // arm target hi (followed by lo byte)
static constexpr uint8_t REG_SET_M2_HI = 0x13;  // pan target hi (followed by lo byte)

static constexpr uint8_t CMD_STOP      = 0x01;
static constexpr uint8_t CMD_HOME      = 0x02;

// ── ISR-shared state ────────────────────────────────────────
// Written in Wire ISR, read in loop() — always access with ATOMIC_BLOCK in loop().
volatile int16_t m1_target    = 0;
volatile int16_t m2_target    = 0;
volatile bool    pending_stop = false;
volatile bool    pending_home = false;
volatile uint8_t selected_reg = 0;

// ── Main-loop-only state ────────────────────────────────────
static int16_t  m1_pos = 0,  m2_pos = 0;
static uint8_t  i2c_status = 0;

// Non-blocking stepper state — one set per motor
struct StepState {
  int16_t  steps_remain = 0;   // >0 forward, <0 backward, 0 idle
  bool     phase        = false;  // false = rising edge next, true = pulse active
  uint32_t next_us      = 0;
  int16_t  pos_cache    = 0;   // snapshot for consistent hi/lo reads
  uint8_t  pin_step, pin_dir, pin_ena;
};

static StepState m1 = { .pin_step = M1_STEP, .pin_dir = M1_DIR, .pin_ena = M1_ENA };
static StepState m2 = { .pin_step = M2_STEP, .pin_dir = M2_DIR, .pin_ena = M2_ENA };

// ── Driver helpers ──────────────────────────────────────────
static inline void driverEnable (const StepState& s) { digitalWrite(s.pin_ena, LOW);  }
static inline void driverDisable(const StepState& s) { digitalWrite(s.pin_ena, HIGH); }

static void dcSet(bool on) {
  digitalWrite(PIN_RELAY, on ? LOW : HIGH);
}

// ── Non-blocking stepper ────────────────────────────────────
// Fires one pulse edge per call using micros(). Returns true while moving.
static bool stepperTick(StepState& s, int16_t& pos) {
  if (s.steps_remain == 0 && !s.phase) return false;

  uint32_t now = micros();
  if ((long)(now - s.next_us) < 0) return true;  // not yet time for next edge

  if (!s.phase) {
    digitalWrite(s.pin_step, HIGH);
    s.phase   = true;
    s.next_us = now + STEP_HALF_US;
  } else {
    digitalWrite(s.pin_step, LOW);
    s.phase   = false;
    s.next_us = now + STEP_HALF_US;
    if (s.steps_remain > 0) { pos++; s.steps_remain--; }
    else                    { pos--; s.steps_remain++; }
  }
  return s.steps_remain != 0 || s.phase;
}

static void startMove(StepState& s, int16_t pos, int16_t target) {
  int16_t delta = target - pos;
  if (delta == 0) return;
  digitalWrite(s.pin_dir, delta > 0 ? HIGH : LOW);
  delayMicroseconds(5);  // DIR setup time required by driver
  s.steps_remain = delta;
  s.next_us      = micros();
  driverEnable(s);
}

static void stopMotor(StepState& s) {
  s.steps_remain = 0;
  s.phase        = false;
  digitalWrite(s.pin_step, LOW);
  driverDisable(s);
}

// ── I2C callbacks ───────────────────────────────────────────
void onReceive(int n) {
  if (n < 1) return;
  selected_reg = Wire.read();
  if (n == 1) return;

  uint8_t val = Wire.read();
  switch (selected_reg) {
    case REG_CMD:
      if      (val == CMD_STOP) pending_stop = true;
      else if (val == CMD_HOME) pending_home = true;
      break;
    case REG_SET_M1_HI:
      if (n >= 3) { uint8_t lo = Wire.read(); m1_target = (int16_t)((val << 8) | lo); }
      break;
    case REG_SET_M2_HI:
      if (n >= 3) { uint8_t lo = Wire.read(); m2_target = (int16_t)((val << 8) | lo); }
      break;
  }
}

void onRequest() {
  // Snapshot position on HI read so the paired LO read returns a consistent value,
  // even though Python issues two separate I2C transactions for hi and lo.
  // arm_pos / pan_pos are only written in loop() (non-ISR), so reading here is safe.
  switch (selected_reg) {
    case REG_M1_POS_HI: m1.pos_cache = m1_pos; Wire.write((uint8_t)(m1.pos_cache >> 8));   break;
    case REG_M1_POS_LO:                         Wire.write((uint8_t)(m1.pos_cache & 0xFF)); break;
    case REG_M2_POS_HI: m2.pos_cache = m2_pos; Wire.write((uint8_t)(m2.pos_cache >> 8));   break;
    case REG_M2_POS_LO:                         Wire.write((uint8_t)(m2.pos_cache & 0xFF)); break;
    case REG_STATUS:    Wire.write(i2c_status); break;
    default:            Wire.write(0xFF);
  }
}

// ── Serial command parser ───────────────────────────────────
// Commands (send with newline):
//   A<n>  — move arm  (M1) to step position n
//   P<n>  — move pan  (M2) to step position n
//   HOME  — both motors to 0
//   STOP  — stop both motors immediately
//   STATUS — print state
static void handleSerial() {
  static char    buf[16];
  static uint8_t idx = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c != '\n') { if (idx < sizeof(buf) - 1) buf[idx++] = c; continue; }
    buf[idx] = '\0';
    idx = 0;

    if (buf[0] == 'A' || buf[0] == 'a') {
      int16_t t = (int16_t)atoi(buf + 1);
      ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m1_target = t; }
      Serial.print(F("[serial] arm → ")); Serial.println(t);
    } else if (buf[0] == 'P' || buf[0] == 'p') {
      int16_t t = (int16_t)atoi(buf + 1);
      ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m2_target = t; }
      Serial.print(F("[serial] pan → ")); Serial.println(t);
    } else if (strncasecmp(buf, "HOME",   4) == 0) { pending_home = true;
    } else if (strncasecmp(buf, "STOP",   4) == 0) { pending_stop = true;
    } else if (strncasecmp(buf, "STATUS", 6) == 0) {
      int16_t t1, t2;
      ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { t1 = m1_target; t2 = m2_target; }
      Serial.print(F("arm=")); Serial.print(m1_pos); Serial.print(F("/")); Serial.print(t1);
      Serial.print(F(" pan=")); Serial.print(m2_pos); Serial.print(F("/")); Serial.println(t2);
    }
  }
}

// ── Setup ───────────────────────────────────────────────────
void setup() {
  pinMode(M1_STEP,   OUTPUT); digitalWrite(M1_STEP, LOW);
  pinMode(M1_DIR,    OUTPUT); digitalWrite(M1_DIR,  LOW);
  pinMode(M1_ENA,    OUTPUT); driverDisable(m1);

  pinMode(M2_STEP,   OUTPUT); digitalWrite(M2_STEP, LOW);
  pinMode(M2_DIR,    OUTPUT); digitalWrite(M2_DIR,  LOW);
  pinMode(M2_ENA,    OUTPUT); driverDisable(m2);

  pinMode(PIN_RELAY, OUTPUT); dcSet(false);

  Serial.begin(115200);
  Wire.begin(I2C_ADDRESS);
  Wire.onReceive(onReceive);
  Wire.onRequest(onRequest);

  Serial.println(F("[plater] ready  I2C=0x43"));
  Serial.println(F("Cmds: A<n>  P<n>  HOME  STOP  STATUS"));
}

// ── Loop ────────────────────────────────────────────────────
void loop() {
  handleSerial();

  // Atomically snapshot ISR-shared flags
  bool    do_stop, do_home;
  int16_t t1, t2;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    do_stop = pending_stop;  pending_stop = false;
    do_home = pending_home;  pending_home = false;
    t1 = m1_target;
    t2 = m2_target;
  }

  if (do_stop) {
    stopMotor(m1); stopMotor(m2);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m1_target = m1_pos; m2_target = m2_pos; }
    t1 = m1_pos; t2 = m2_pos;
    Serial.println(F("[CMD] stop"));
  }

  if (do_home) {
    if (m1.steps_remain) stopMotor(m1);
    if (m2.steps_remain) stopMotor(m2);
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { m1_target = 0; m2_target = 0; }
    t1 = 0; t2 = 0;
    Serial.println(F("[CMD] home"));
  }

  // Start moves when idle and target changed
  if (m1.steps_remain == 0 && !m1.phase && m1_pos != t1) {
    Serial.print(F("[arm] → ")); Serial.println(t1);
    startMove(m1, m1_pos, t1);
  }
  if (m2.steps_remain == 0 && !m2.phase && m2_pos != t2) {
    Serial.print(F("[pan] → ")); Serial.println(t2);
    startMove(m2, m2_pos, t2);
  }

  bool m1_moving = stepperTick(m1, m1_pos);
  bool m2_moving = stepperTick(m2, m2_pos);

  // Update busy bits
  uint8_t new_status = (m1_moving ? 0x01 : 0x00) | (m2_moving ? 0x02 : 0x00);

  if (!m1_moving && (i2c_status & 0x01)) {
    Serial.print(F("[arm] done pos=")); Serial.println(m1_pos);
    driverDisable(m1);
  }
  if (!m2_moving && (i2c_status & 0x02)) {
    Serial.print(F("[pan] done pos=")); Serial.println(m2_pos);
    driverDisable(m2);
  }

  i2c_status = new_status;
}
