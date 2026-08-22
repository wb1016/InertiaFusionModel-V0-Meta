// ============================================================================
// imumanipulator.ino - 3-Axis Gyroscope Manipulator Controller
// ============================================================================
// Target:  ATmega1284P on Ender-3 Melzi board (MightyCore / urboot bootloader)
// Purpose: Benchmarks 6-axis IMUs by rotating them through known trajectories.
//
// Hardware Pin Mapping (Ender-3 Melzi v1.1.x):
//   Motor 0 (X):  STEP=PD7(D15), DIR=PC5(D21), ENA=PD6(D14)
//   Motor 1 (Y):  STEP=PC6(D22), DIR=PC7(D23), ENA=PD6(D14)  <- shared w/ X
//   Motor 2 (Z):  STEP=PB3(D3),  DIR=PB2(D2),  ENA=PA5(D26)
//   E-Stop btn:   PD2(D10) - external interrupt INT0 (wire to GND, uses pullup)
//
// Microstepping: fixed at 16x by PCB (cannot be changed in software).
// ============================================================================

#include <avr/interrupt.h>
#include <avr/pgmspace.h>
#include <math.h>
#include <string.h>

// ---------------------------------------------------------------------------
//  CONFIGURATION - tweak these for your manipulator
// ---------------------------------------------------------------------------

// Steps per degree of rotation.  Default assumes 1.8 deg stepper, 16x microstep,
// and NO additional gearing: 200 * 16 / 360 ~= 8.889 steps/deg.
// If your manipulator has gearing (e.g. belt drive, worm gear), set this:
//   STEPS_PER_DEGREE = (motor_steps_per_rev * microsteps * gear_ratio) / 360.0
#define STEPS_PER_DEGREE       8.8889f

// Maximum angular travel from home in each direction (degrees)
#define MAX_ANGLE_DEG          90

// Derived: max steps in each direction from home position
#define MAX_STEPS_FROM_HOME    ((int32_t)(MAX_ANGLE_DEG * STEPS_PER_DEGREE))

// Serial baud rate
#define SERIAL_BAUD            115200

// Command queue capacity (circular buffer)
#define QUEUE_CAPACITY         32

// Maximum line length for a single serial command (including terminator)
#define SERIAL_BUF_SIZE        80

// Step pulse width in microseconds (A4988 / DRV8825 need >= 1.9 us)
#define STEP_PULSE_US          3

// Default acceleration in steps/s^2 (used when not specified in command)
#define DEFAULT_ACCEL          800

// Default max speed in steps/s (used when not specified in command)
#define DEFAULT_MAX_SPEED      1500

// Minimum step delay in us  (capped to prevent missed steps at high speed)
#define MIN_STEP_DELAY_US      150

// Maximum step delay in us  (startup delay for acceleration ramp)
#define MAX_STEP_DELAY_US      4000

// ---------------------------------------------------------------------------
//  PIN DEFINITIONS
// ---------------------------------------------------------------------------

struct MotorPins {
  uint8_t step;
  uint8_t dir;
  uint8_t enable;
};

// Motor 0 = X, Motor 1 = Y, Motor 2 = Z
// Stored in PROGMEM to save RAM
static const MotorPins MOTOR_PINS[3] PROGMEM = {
  { 15, 21, 14 },   // X: STEP=PD7(D15), DIR=PC5(D21), ENA=PD6(D14)
  { 22, 23, 14 },   // Y: STEP=PC6(D22), DIR=PC7(D23), ENA=PD6(D14) (shared)
  {  3,  2, 26 },   // Z: STEP=PB3(D3),  DIR=PB2(D2),  ENA=PA5(D26)
};

// Emergency-stop button (INT0 - external interrupt 0 on PD2 / D10)
#define ESTOP_PIN              10

// Always-on system cooling fan (FAN1 on PB4 / D4)
#define FAN_PIN                4

// ---------------------------------------------------------------------------
//  GLOBAL STATE
// ---------------------------------------------------------------------------

// Per-motor tracking - volatile because ISR reads/writes enabled flags
static volatile bool    motorEnabled[3]  = { false, false, false };
static volatile int32_t motorPosition[3] = { 0, 0, 0 };        // steps from home

// Emergency stop flag - set by ISR, cleared only by explicit unlock command
static volatile bool    estopActive = false;

// Per-motor move state (allows simultaneous multi-axis moves)
typedef struct {
  bool     active;        // this motor has a move in progress
  int32_t  target;        // absolute target position in steps
  bool     dir;           // direction (true = positive / CW)

  // Acceleration ramp state
  uint32_t stepDelayUs;   // current delay between steps in us
  uint32_t accelEndStep;  // step count at which acceleration ends
  uint32_t decelStart;    // step count at which deceleration begins
  uint32_t stepCount;     // steps taken so far in this move
  uint32_t totalSteps;    // total steps in this move (absolute)

  // Precomputed acceleration constant:  c0 = 1e6 * sqrt(2 / accel)
  float    c0;

  // Minimum delay corresponding to max speed
  uint32_t minDelayUs;
} MoveState;

static MoveState mv[3];                 // one per motor
static uint32_t  lastStepUs[3];        // micros() at last step pulse, per motor

// Coordinated arc move (G2/G3).  All three axes are driven together along a
// circular arc in joint space at a single S-curve (jerk-limited) feedrate.
typedef struct {
  bool     active;
  float    center[3];   // arc center (steps)
  float    u[3], v[3];  // orthonormal basis of the arc plane (unit)
  float    R;           // radius (steps)
  float    alpha;       // start angle in the (u,v) plane (rad)
  float    sign;        // +1 (CCW) / -1 (CW)
  float    L;           // path length (steps)
  float    s;           // current path position (steps)
  float    feed;        // current feedrate (steps/s)
  float    V, A, J;     // profile: target speed, accel, jerk
  float    tAcc, tCruise;  // S-curve phase durations (s)
  float    t;           // time into the move (s)
  uint32_t stepDelayUs;
  uint32_t lastStepUs;
} ArcMove;

static ArcMove arc;

// Continuous-accel move (G4).  All axes integrate at constant accel for a
// fixed duration, then the next segment continues from the resulting velocity
// (no stop between segments).
typedef struct {
  bool     active;
  float    acc[3];    // accel (steps/s^2)
  float    vel[3];    // current velocity (steps/s)
  float    frac[3];   // fractional-step accumulator (for DDA stepping)
  float    dt;        // remaining duration (s)
  float    t;         // elapsed (s)
  uint32_t stepDelayUs;
  uint32_t lastStepUs;
} ContMove;

static ContMove cont;

// Group-move coordination
static bool    groupMoveActive   = false;
static uint8_t groupStartedMask  = 0;    // bitmask: motors started in this group
static uint8_t groupDoneMask     = 0;    // bitmask: motors that have finished

// ---------------------------------------------------------------------------
//  COMMAND QUEUE  (circular buffer of command strings)
// ---------------------------------------------------------------------------

static char queueBuffer[QUEUE_CAPACITY][SERIAL_BUF_SIZE];
static volatile uint8_t queueHead  = 0;
static volatile uint8_t queueTail  = 0;
static volatile uint8_t queueCount = 0;

// Incoming line assembly from serial
static char    serialLine[SERIAL_BUF_SIZE];
static uint8_t serialPos = 0;

// ---------------------------------------------------------------------------
//  FORWARD DECLARATIONS
// ---------------------------------------------------------------------------

static void processCommand(const char *cmd);
static bool motorMoveStart(uint8_t m, int32_t steps, uint32_t accel, uint32_t maxSpeed);
static void motorStep(uint8_t m);
static void motorFinish(uint8_t m);
static void enableMotor(uint8_t m);
static void disableMotor(uint8_t m);
static void zeroMotor(uint8_t m);
static void emergencyStop();
static void abortAllMoves();
static void clearQueue();
static bool anyMotorActive();
static void printTimestamp();
static void printMotorState(uint8_t m);
static void printReport(const __FlashStringHelper *msg);
static void printAngle(int32_t steps);
static bool queuePush(const char *cmd);
static bool queuePop(char *out, uint8_t maxLen);

// Coordinated arc engine
static bool arcMoveStart(int32_t dx, int32_t dy, int32_t dz,
                         int32_t cx, int32_t cy, int32_t cz,
                         uint32_t accel, uint32_t maxSpeed);
static void arcStep();
static void arcFinish();
static void arcAbort();

// Continuous-accel engine
static bool contMoveStart(float ax, float ay, float az,
                          float vx, float vy, float vz, float dt);
static void contStep();
static void contFinish();
static void contAbort();

// Utility: read motor pin from PROGMEM
static inline uint8_t motorStepPin(uint8_t m) { return pgm_read_byte(&MOTOR_PINS[m].step);   }
static inline uint8_t motorDirPin(uint8_t m)  { return pgm_read_byte(&MOTOR_PINS[m].dir);    }
static inline uint8_t motorEnaPin(uint8_t m)  { return pgm_read_byte(&MOTOR_PINS[m].enable); }

// Parse a signed float from `*p`, advancing p past the number.  Returns 0 on
// no-parse (caller checks whether p advanced).
static float parseFloat(const char **p) {
  const char *s = *p;
  while (*s == ' ' || *s == '\t') s++;
  bool neg = false;
  if (*s == '-') { neg = true; s++; }
  else if (*s == '+') s++;
  float val = 0.0f;
  bool any = false;
  while (*s >= '0' && *s <= '9') { val = val * 10.0f + (*s - '0'); s++; any = true; }
  if (*s == '.') {
    s++;
    float frac = 0.1f;
    while (*s >= '0' && *s <= '9') { val += (*s - '0') * frac; frac *= 0.1f; s++; any = true; }
  }
  if (!any) return 0.0f;
  *p = s;
  return neg ? -val : val;
}

// ---------------------------------------------------------------------------
//  SETUP
// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(SERIAL_BAUD);
  while (!Serial) { /* wait for USB-serial on native-USB MCUs */ }

  // Initialise motor pins - all disabled at startup
  for (uint8_t i = 0; i < 3; i++) {
    pinMode(motorStepPin(i), OUTPUT);
    pinMode(motorDirPin(i),  OUTPUT);
    pinMode(motorEnaPin(i),  OUTPUT);
    digitalWrite(motorStepPin(i), LOW);
    digitalWrite(motorDirPin(i),  LOW);
    digitalWrite(motorEnaPin(i),  HIGH);   // active-LOW: HIGH = disabled
    mv[i].active     = false;
    mv[i].stepDelayUs = MAX_STEP_DELAY_US;
    lastStepUs[i]     = 0;
  }

  // Emergency-stop button on INT0 (PD2 / D10)
  pinMode(ESTOP_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ESTOP_PIN), isrEstop, FALLING);

  // System cooling fan - always on
  pinMode(FAN_PIN, OUTPUT);
  digitalWrite(FAN_PIN, HIGH);

  // Startup banner
  delay(200);
  printReport(F("IMUManipulator v2.0 - 3-axis gyro manipulator"));
  printTimestamp(); Serial.println(F("  IDLE"));
  Serial.println(F("Commands:"));
  Serial.println(F("  M<n> E / D              Enable / Disable motor n"));
  Serial.println(F("  M<n> S<steps> [A<accel>] [V<max>]  Single-axis move"));
  Serial.println(F("  G X<st> [Y<st>] [Z<st>] [A<accel>] [V<max>]   Group move"));
  Serial.println(F("  Z<n>                    Zero position (n = 0,1,2 or * for all)"));
  Serial.println(F("  ?                       Status"));
  Serial.println(F("  !                       Emergency stop"));
  Serial.println(F("  ;                       Separate multiple commands on one line"));
  Serial.println(F("Note: M0/M1 share enable pin - enabling one affects both."));
}

// ---------------------------------------------------------------------------
//  MAIN LOOP
// ---------------------------------------------------------------------------

void loop() {
  // ---- 1. Ingest serial bytes into a line buffer --------------------------
  while (Serial.available() > 0) {
    char c = (char)Serial.read();

    if (c == '\n' || c == '\r') {
      if (serialPos > 0) {
        serialLine[serialPos] = '\0';
        serialPos = 0;

        // Split on semicolons and enqueue each sub-command
        char *saveptr;
        char *token = strtok_r(serialLine, ";", &saveptr);
        while (token != NULL) {
          while (*token == ' ' || *token == '\t') token++;
          if (*token != '\0') {
            if (!queuePush(token)) {
              printReport(F("ERROR: command queue full - command dropped"));
            }
          }
          token = strtok_r(NULL, ";", &saveptr);
        }
      }
    } else if (serialPos < SERIAL_BUF_SIZE - 1) {
      serialLine[serialPos++] = c;
    }
  }

  // ---- 2. Dequeue and execute next command (if all idle & not e-stopped) --
  if (!anyMotorActive() && !estopActive && queueCount > 0) {
    char cmd[SERIAL_BUF_SIZE];
    if (queuePop(cmd, SERIAL_BUF_SIZE)) {
      printTimestamp(); Serial.print(F(" EXEC: ")); Serial.println(cmd);
      processCommand(cmd);
    }
  }

  // ---- 3. Step active motors (non-blocking) + coordinated motion ----------
  if (cont.active && !estopActive) {
    uint32_t now = micros();
    if ((now - cont.lastStepUs) >= cont.stepDelayUs) {
      contStep();
      cont.lastStepUs = now;
    }
  }
  if (arc.active && !estopActive) {
    uint32_t now = micros();
    if ((now - arc.lastStepUs) >= arc.stepDelayUs) {
      arcStep();
      arc.lastStepUs = now;
    }
  }
  for (uint8_t i = 0; i < 3; i++) {
    if (mv[i].active && !estopActive) {
      uint32_t now = micros();
      if ((now - lastStepUs[i]) >= mv[i].stepDelayUs) {
        motorStep(i);
        lastStepUs[i] = now;
      }
    }
  }
}

// ---------------------------------------------------------------------------
//  INTERRUPT SERVICE ROUTINE - Emergency Stop (INT0, falling edge)
// ---------------------------------------------------------------------------

void isrEstop() {
  estopActive = true;

  for (uint8_t i = 0; i < 3; i++) {
    digitalWrite(motorEnaPin(i), HIGH);  // active-LOW disable
    motorEnabled[i] = false;
  }

  arcAbort();
  contAbort();
  abortAllMoves();
  clearQueue();
}

// ---------------------------------------------------------------------------
//  COMMAND PARSER
// ---------------------------------------------------------------------------

static void processCommand(const char *cmd) {
  while (*cmd == ' ' || *cmd == '\t') cmd++;
  if (*cmd == '\0') return;

  // --- Emergency stop  "!" ---
  if (*cmd == '!') {
    emergencyStop();
    return;
  }

  // --- Status query  "?" ---
  if (*cmd == '?') {
    printTimestamp(); Serial.println(F(" STATUS:"));
    for (uint8_t i = 0; i < 3; i++) { printMotorState(i); }
    Serial.print(F("  Queue: ")); Serial.print(queueCount);
    Serial.print('/');           Serial.println(QUEUE_CAPACITY);
    Serial.print(F("  E-stop: "));
    Serial.println(estopActive ? F("ACTIVE") : F("clear"));
    return;
  }

  // --- Zero position  "Z<n>" ---
  if (*cmd == 'Z' || *cmd == 'z') {
    cmd++;
    while (*cmd == ' ' || *cmd == '\t') cmd++;

    if (*cmd == '*') {
      // Zero all
      for (uint8_t i = 0; i < 3; i++) zeroMotor(i);
      return;
    }
    if (*cmd >= '0' && *cmd <= '2') {
      zeroMotor((uint8_t)(*cmd - '0'));
      return;
    }
    printReport(F("ERROR: Z requires motor 0,1,2 or *"));
    return;
  }

  // --- Continuous-accel move  "G4 AX<st/s2> AY<st/s2> AZ<st/s2> VX<st/s> VY<st/s> VZ<st/s> D<s>" ---
  if ((*cmd == 'G' || *cmd == 'g') && cmd[1] == '4') {
    cmd += 2;
    float ax = 0, ay = 0, az = 0;
    float vx = 0, vy = 0, vz = 0;
    float dt = 1.0f;
    bool hasAcc = false;

    while (*cmd) {
      while (*cmd == ' ' || *cmd == '\t') cmd++;
      if (*cmd == '\0') break;
      char axis = *cmd | 0x20;
      cmd++;
      char *end;
      if (axis == 'a') {
        char sub = *cmd | 0x20;
        if (sub == 'x' || sub == 'y' || sub == 'z') {
          cmd++;
          const char *cp = cmd;
          float val = parseFloat(&cp);
          if (cp == cmd) { printReport(F("ERROR: G4 bad accel")); return; }
          cmd = cp;
          if (sub == 'x') ax = val; else if (sub == 'y') ay = val; else az = val;
          hasAcc = true;
        } else {
          printReport(F("ERROR: G4 expected AX/AY/AZ")); return;
        }
      } else if (axis == 'v') {
        char sub = *cmd | 0x20;
        if (sub == 'x' || sub == 'y' || sub == 'z') {
          cmd++;
          const char *cp = cmd;
          float val = parseFloat(&cp);
          if (cp == cmd) { printReport(F("ERROR: G4 bad velocity")); return; }
          cmd = cp;
          if (sub == 'x') vx = val; else if (sub == 'y') vy = val; else vz = val;
        } else {
          printReport(F("ERROR: G4 expected VX/VY/VZ")); return;
        }
      } else if (axis == 'd') {
        const char *cp = cmd;
        dt = parseFloat(&cp);
        if (cp == cmd) { printReport(F("ERROR: G4 bad duration")); return; }
        cmd = cp;
      } else {
        printReport(F("ERROR: G4 unknown parameter"));
        return;
      }
    }
    if (!hasAcc) {
      printReport(F("ERROR: G4 requires AX/AY/AZ"));
      return;
    }
    if (dt <= 0.0f) dt = 0.1f;

    if (!contMoveStart(ax, ay, az, vx, vy, vz, dt)) {
      printReport(F("ERROR: G4 rejected"));
      return;
    }
    return;
  }

  // --- Coordinated arc move  "G2/G3 X<st> Y<st> Z<st> I<st> J<st> K<st> A<accel> V<max>" ---
  if ((*cmd == 'G' || *cmd == 'g') && (cmd[1] == '2' || cmd[1] == '3')) {
    cmd += 2;
    int32_t xSteps = 0, ySteps = 0, zSteps = 0;
    int32_t cx = 0, cy = 0, cz = 0;
    bool hasX = false, hasY = false, hasZ = false;
    bool hasC = false;
    uint32_t accel = DEFAULT_ACCEL;
    uint32_t maxSpeed = DEFAULT_MAX_SPEED;

    while (*cmd) {
      while (*cmd == ' ' || *cmd == '\t') cmd++;
      if (*cmd == '\0') break;
      char axis = *cmd | 0x20;
      cmd++;
      char *end;
      if (axis == 'x' || axis == 'y' || axis == 'z') {
        int32_t val = (int32_t)strtol(cmd, &end, 10);
        if (end == cmd) { printReport(F("ERROR: G2 missing value")); return; }
        cmd = end;
        if (axis == 'x') { xSteps = val; hasX = true; }
        else if (axis == 'y') { ySteps = val; hasY = true; }
        else { zSteps = val; hasZ = true; }
      } else if (axis == 'i' || axis == 'j' || axis == 'k') {
        int32_t val = (int32_t)strtol(cmd, &end, 10);
        if (end == cmd) { printReport(F("ERROR: G2 missing center")); return; }
        cmd = end;
        if (axis == 'i') cx = val;
        else if (axis == 'j') cy = val;
        else cz = val;
        hasC = true;
      } else if (axis == 'a') {
        accel = (uint32_t)strtoul(cmd, &end, 10);
        if (end == cmd) accel = DEFAULT_ACCEL; else cmd = end;
        if (accel < 10) accel = 10;
      } else if (axis == 'v') {
        maxSpeed = (uint32_t)strtoul(cmd, &end, 10);
        if (end == cmd) maxSpeed = DEFAULT_MAX_SPEED; else cmd = end;
        if (maxSpeed < 10) maxSpeed = 10;
      } else {
        printReport(F("ERROR: G2 unknown parameter"));
        return;
      }
    }

    if (!hasX && !hasY && !hasZ) {
      printReport(F("ERROR: G2 requires at least one axis"));
      return;
    }
    if (!hasC) {
      printReport(F("ERROR: G2 requires I/J/K center"));
      return;
    }

    if (!arcMoveStart(xSteps, ySteps, zSteps, cx, cy, cz, accel, maxSpeed)) {
      printReport(F("ERROR: G2 arc rejected"));
      return;
    }

    printTimestamp();
    Serial.print(F("  GROUP-START  mask=0x"));
    uint8_t mask = (hasX ? 1 : 0) | (hasY ? 2 : 0) | (hasZ ? 4 : 0);
    Serial.print(mask, HEX);
    Serial.print(F("  accel="));  Serial.print(accel);
    Serial.print(F("  max="));    Serial.println(maxSpeed);
    return;
  }

  // --- Group move  "G X<steps> [Y<steps>] [Z<steps>] [A<accel>] [V<max>]" ---
  if (*cmd == 'G' || *cmd == 'g') {
    cmd++;

    int32_t  xSteps = 0, ySteps = 0, zSteps = 0;
    bool     hasX = false, hasY = false, hasZ = false;
    uint32_t accel   = DEFAULT_ACCEL;
    uint32_t maxSpeed = DEFAULT_MAX_SPEED;

    while (*cmd) {
      while (*cmd == ' ' || *cmd == '\t') cmd++;
      if (*cmd == '\0') break;

      char axis = *cmd | 0x20;  // lowercase
      if (axis == 'x' || axis == 'y' || axis == 'z') {
        cmd++;
        char *end;
        int32_t val = (int32_t)strtol(cmd, &end, 10);
        if (end == cmd) { printReport(F("ERROR: G missing value after axis")); return; }
        cmd = end;
        switch (axis) {
          case 'x': xSteps = val; hasX = true; break;
          case 'y': ySteps = val; hasY = true; break;
          case 'z': zSteps = val; hasZ = true; break;
        }
      } else if (axis == 'a') {
        cmd++;
        char *end;
        accel = (uint32_t)strtoul(cmd, &end, 10);
        if (end == cmd) accel = DEFAULT_ACCEL; else cmd = end;
        if (accel < 10) accel = 10;
      } else if (axis == 'v') {
        cmd++;
        char *end;
        maxSpeed = (uint32_t)strtoul(cmd, &end, 10);
        if (end == cmd) maxSpeed = DEFAULT_MAX_SPEED; else cmd = end;
        if (maxSpeed < 10) maxSpeed = 10;
      } else {
        printReport(F("ERROR: G unknown parameter"));
        return;
      }
    }

    if (!hasX && !hasY && !hasZ) {
      printReport(F("ERROR: G requires at least one axis (X/Y/Z)"));
      return;
    }

    // --- Start group move ---
    groupMoveActive  = true;
    groupStartedMask = 0;
    groupDoneMask    = 0;

    bool anyStarted = false;
    if (hasX && motorMoveStart(0, xSteps, accel, maxSpeed)) {
      groupStartedMask |= (1 << 0); anyStarted = true;
    }
    if (hasY && motorMoveStart(1, ySteps, accel, maxSpeed)) {
      groupStartedMask |= (1 << 1); anyStarted = true;
    }
    if (hasZ && motorMoveStart(2, zSteps, accel, maxSpeed)) {
      groupStartedMask |= (1 << 2); anyStarted = true;
    }

    if (!anyStarted) {
      // All individual starts failed (e.g. all limit-violated)
      groupMoveActive = false;
    }

    printTimestamp();
    Serial.print(F("  GROUP-START  mask=0x"));
    Serial.print(groupStartedMask, HEX);
    Serial.print(F("  accel="));  Serial.print(accel);
    Serial.print(F("  max="));    Serial.println(maxSpeed);
    return;
  }

  // --- Motor command:  M<n> ... ---
  if (*cmd == 'M' || *cmd == 'm') {
    cmd++;
    if (*cmd < '0' || *cmd > '9') {
      printReport(F("ERROR: bad motor index after 'M'"));
      return;
    }
    uint8_t motor = (uint8_t)(*cmd - '0');
    if (motor > 2) {
      printReport(F("ERROR: motor index must be 0, 1, or 2"));
      return;
    }
    cmd++;
    while (*cmd == ' ' || *cmd == '\t') cmd++;

    // Enable / Disable
    if (*cmd == 'E' || *cmd == 'e') { enableMotor(motor);  return; }
    if (*cmd == 'D' || *cmd == 'd') { disableMotor(motor); return; }

    // Single-axis move:  M<n> S<steps> [A<accel>] [V<max>]
    if (*cmd == 'S' || *cmd == 's') {
      cmd++;
      char *end;
      int32_t steps = (int32_t)strtol(cmd, &end, 10);
      if (end == cmd) { printReport(F("ERROR: missing steps after 'S'")); return; }
      cmd = end;
      if (steps == 0) { printReport(F("ERROR: step count must be non-zero")); return; }

      uint32_t accel = DEFAULT_ACCEL;
      while (*cmd == ' ' || *cmd == '\t') cmd++;
      if (*cmd == 'A' || *cmd == 'a') {
        cmd++;
        accel = (uint32_t)strtoul(cmd, &end, 10);
        if (end == cmd) accel = DEFAULT_ACCEL; else cmd = end;
        if (accel < 10) accel = 10;
      }

      uint32_t maxSpeed = DEFAULT_MAX_SPEED;
      while (*cmd == ' ' || *cmd == '\t') cmd++;
      if (*cmd == 'V' || *cmd == 'v') {
        cmd++;
        maxSpeed = (uint32_t)strtoul(cmd, &end, 10);
        if (end == cmd) maxSpeed = DEFAULT_MAX_SPEED; else cmd = end;
        if (maxSpeed < 10) maxSpeed = 10;
      }

      // Single-axis: group-move tracking is OFF - DONE prints immediately
      groupMoveActive = false;
      motorMoveStart(motor, steps, accel, maxSpeed);
      return;
    }

    printReport(F("ERROR: expected E, D, or S after motor number"));
    return;
  }

  printReport(F("ERROR: unknown command"));
}

// ---------------------------------------------------------------------------
//  MOTOR ENABLE / DISABLE / ZERO
// ---------------------------------------------------------------------------

static void enableMotor(uint8_t m) {
  if (estopActive) {
    estopActive = false;
    printReport(F("E-stop cleared by motor enable"));
  }
  digitalWrite(motorEnaPin(m), LOW);   // active-LOW: LOW = enabled
  motorEnabled[m] = true;

  printTimestamp();
  Serial.print(F("  Motor ")); Serial.print(m);
  Serial.println(F(" ENABLED"));
  if (m == 0 || m == 1) {
    Serial.println(F("     (M0/M1 share enable pin - both drivers powered)"));
  }
}

static void disableMotor(uint8_t m) {
  digitalWrite(motorEnaPin(m), HIGH);  // active-LOW: HIGH = disabled
  motorEnabled[m] = false;

  printTimestamp();
  Serial.print(F("  Motor ")); Serial.print(m);
  Serial.println(F(" DISABLED"));
}

static void zeroMotor(uint8_t m) {
  if (mv[m].active || arc.active || cont.active) {
    printReport(F("ERROR: cannot zero while motor is moving"));
    return;
  }
  int32_t old = motorPosition[m];
  motorPosition[m] = 0;

  printTimestamp();
  Serial.print(F("  Motor ")); Serial.print(m);
  Serial.print(F(" zeroed  (was "));  Serial.print(old);
  Serial.print(F(" steps, ")); printAngle(old); Serial.println(')');
}

// ---------------------------------------------------------------------------
//  EMERGENCY STOP  (software-triggered, e.g. by "!" over serial)
// ---------------------------------------------------------------------------

static void emergencyStop() {
  estopActive = true;
  for (uint8_t i = 0; i < 3; i++) {
    digitalWrite(motorEnaPin(i), HIGH);
    motorEnabled[i] = false;
  }
  abortAllMoves();
  clearQueue();

  printTimestamp();
  Serial.println(F(" EMERGENCY STOP - all motors disabled, queue flushed"));
  Serial.println(F("     Send 'M0 E' to re-enable."));
}

static void abortAllMoves() {
  for (uint8_t i = 0; i < 3; i++) mv[i].active = false;
  arc.active = false;
  cont.active = false;
  groupMoveActive  = false;
  groupStartedMask = 0;
  groupDoneMask    = 0;
}

// ---------------------------------------------------------------------------
//  MOVE EXECUTION  (trapezoidal acceleration profile)
// ---------------------------------------------------------------------------

// Initialise a single motor move.  Returns false if the limit check fails.
static bool motorMoveStart(uint8_t m, int32_t steps, uint32_t accel, uint32_t maxSpeed) {
  int32_t target = motorPosition[m] + steps;

  // Validate against +/-180 deg soft limits
  if (target < -MAX_STEPS_FROM_HOME || target > MAX_STEPS_FROM_HOME) {
    printTimestamp();
    Serial.print(F(" ERROR: M")); Serial.print(m);
    Serial.print(F(" move exceeds +/-")); Serial.print(MAX_ANGLE_DEG);
    Serial.print(F("deg  (pos="));       Serial.print(motorPosition[m]);
    Serial.print(F(" + "));            Serial.print(steps);
    Serial.print(F(" = "));            Serial.print(target);
    Serial.print(F("  limit=+/-"));      Serial.print(MAX_STEPS_FROM_HOME);
    Serial.println(')');
    return false;
  }

  // Auto-enable motor
  if (!motorEnabled[m]) enableMotor(m);

  bool     dir        = (steps >= 0);
  uint32_t totalSteps = (uint32_t)(dir ? steps : -steps);
  uint32_t minDelayUs = 1000000UL / maxSpeed;
  if (minDelayUs < MIN_STEP_DELAY_US) minDelayUs = MIN_STEP_DELAY_US;

  // Acceleration constant:  c0 = 1e6 * sqrt(2 / accel)
  float c0 = 1000000.0f * sqrtf(2.0f / (float)accel);

  // Steps needed to accelerate from 0 -> maxSpeed:  n = v^2 / (2a)
  uint32_t accelDist = (uint32_t)(((uint64_t)maxSpeed * maxSpeed) / (2UL * accel));

  uint32_t accelEnd, decelStart;
  if (accelDist * 2 >= totalSteps) {
    // Triangular profile - peak speed never reached
    uint32_t half = totalSteps / 2;
    accelEnd   = half;
    decelStart = (totalSteps > half) ? half : totalSteps;
  } else {
    // Trapezoidal profile - accel -> cruise -> decel
    accelEnd   = accelDist;
    decelStart = totalSteps - accelDist;
  }

  // Populate move state for this motor
  mv[m].active       = true;
  mv[m].target       = target;
  mv[m].dir          = dir;
  mv[m].totalSteps   = totalSteps;
  mv[m].stepCount    = 0;
  mv[m].c0           = c0;
  mv[m].minDelayUs   = minDelayUs;
  mv[m].accelEndStep = accelEnd;
  mv[m].decelStart   = decelStart;
  mv[m].stepDelayUs  = MAX_STEP_DELAY_US;

  // Set direction and let driver settle
  digitalWrite(motorDirPin(m), dir ? HIGH : LOW);
  delayMicroseconds(5);

  // Prime the step timer
  lastStepUs[m] = micros();

  // Log
  printTimestamp();
  Serial.print(F("  START M"));  Serial.print(m);
  Serial.print(F(" steps="));    Serial.print(steps);
  Serial.print(F("  -> pos="));   Serial.print(target);
  Serial.print(F(" steps  ("));  printAngle(target); Serial.println(')');

  return true;
}

// ---------------------------------------------------------------------------
//  COORDINATED ARC ENGINE  (G2/G3, S-curve feedrate, DDA stepping)
// ---------------------------------------------------------------------------

// S-curve distance to accelerate from rest to speed V (steps/s).
static float sAccelDist(float V, float A, float J) {
  float Tj = A / J;
  float v1 = A * A / (2.0f * J);
  float d1 = A * A * A / (6.0f * J * J);
  if (V <= v1) {
    float t = sqrtf(2.0f * V / J);
    return (1.0f / 6.0f) * J * t * t * t;
  }
  if (V <= A * A / J) {
    float t = (V - v1) / A;
    return d1 + v1 * t + 0.5f * A * t * t;
  }
  float Tc = (V - A * A / J) / A;
  float v2 = v1 + A * Tc;
  float s2 = d1 + v1 * Tc + 0.5f * A * Tc * Tc;
  float s3 = s2 + v2 * Tj + 0.5f * A * Tj * Tj - (1.0f / 6.0f) * J * Tj * Tj * Tj;
  return s3;
}

// S-curve time to accelerate from rest to speed V.
static float sAccelTime(float V, float A, float J) {
  float Tj = A / J;
  float v1 = A * A / (2.0f * J);
  if (V <= v1) return sqrtf(2.0f * V / J);
  if (V <= A * A / J) return Tj + (V - v1) / A;
  return 2.0f * Tj + (V - A * A / J) / A;
}

// Feedrate at time t into the S-curve (0..tAcc).
static float sVelAt(float t, float V, float A, float J) {
  float Tj = A / J;
  float v1 = A * A / (2.0f * J);
  if (V <= v1) {
    float tt = sqrtf(2.0f * V / J);
    if (t >= tt) return V;
    return 0.5f * J * t * t;
  }
  if (V <= A * A / J) {
    float t1 = (V - v1) / A;
    if (t <= Tj) return 0.5f * J * t * t;
    if (t <= Tj + t1) return v1 + A * (t - Tj);
    return V;
  }
  float Tc = (V - A * A / J) / A;
  if (t <= Tj) return 0.5f * J * t * t;
  if (t <= Tj + Tc) return v1 + A * (t - Tj);
  float dt = t - (Tj + Tc);
  return v1 + A * Tc + A * dt - 0.5f * J * dt * dt;
}

static bool arcMoveStart(int32_t dx, int32_t dy, int32_t dz,
                         int32_t cx, int32_t cy, int32_t cz,
                         uint32_t accel, uint32_t maxSpeed) {
  // Start position (steps).
  float p0[3] = { (float)motorPosition[0], (float)motorPosition[1],
                  (float)motorPosition[2] };
  float center[3] = { p0[0] + cx, p0[1] + cy, p0[2] + cz };
  float end[3] = { p0[0] + dx, p0[1] + dy, p0[2] + dz };

  // Radius vector from center to start.
  float r0[3] = { p0[0] - center[0], p0[1] - center[1], p0[2] - center[2] };
  float R = sqrtf(r0[0] * r0[0] + r0[1] * r0[1] + r0[2] * r0[2]);
  if (R < 1.0f) return false;  // degenerate

  // Rotation axis n = r0 x r1.
  float r1[3] = { end[0] - center[0], end[1] - center[1], end[2] - center[2] };
  float n[3] = { r0[1] * r1[2] - r0[2] * r1[1],
                 r0[2] * r1[0] - r0[0] * r1[2],
                 r0[0] * r1[1] - r0[1] * r1[0] };
  float nn = sqrtf(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
  if (nn < 1.0f) return false;  // collinear

  // Orthonormal basis (u,v) in the arc plane.
  float u[3] = { r0[0] / R, r0[1] / R, r0[2] / R };
  float v[3] = { n[1] * u[2] - n[2] * u[1],
                 n[2] * u[0] - n[0] * u[2],
                 n[0] * u[1] - n[1] * u[0] };
  float vn = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  if (vn < 1.0f) return false;
  for (uint8_t i = 0; i < 3; i++) v[i] /= vn;

  // Sweep angle (signed).
  float cosPhi = (r1[0] * r0[0] + r1[1] * r0[1] + r1[2] * r0[2]) / (R * R);
  float sinPhi = (r1[0] * v[0] + r1[1] * v[1] + r1[2] * v[2]) / R;
  float sweep = atan2f(sinPhi, cosPhi);
  if (fabsf(sweep) < 1e-4f) return false;

  // Path length and S-curve profile.
  float L = R * fabsf(sweep);
  float V = (float)maxSpeed;
  float A = (float)accel;
  float J = 200000.0f;  // steps/s^3
  float dV = sAccelDist(V, A, J);
  float tAcc, tCruise;
  if (2.0f * dV <= L) {
    tAcc = sAccelTime(V, A, J);
    tCruise = (L - 2.0f * dV) / V;
  } else {
    // Peak speed limited by the short arc.
    float lo = 0.0f, hi = V;
    for (uint8_t it = 0; it < 40; it++) {
      float mid = 0.5f * (lo + hi);
      if (2.0f * sAccelDist(mid, A, J) < L) lo = mid; else hi = mid;
    }
    V = 0.5f * (lo + hi);
    tAcc = sAccelTime(V, A, J);
    tCruise = 0.0f;
  }

  arc.active = true;
  for (uint8_t i = 0; i < 3; i++) {
    arc.center[i] = center[i];
    arc.u[i] = u[i];
    arc.v[i] = v[i];
  }
  arc.R = R;
  arc.alpha = atan2f(r0[0] * v[0] + r0[1] * v[1] + r0[2] * v[2],
                     r0[0] * u[0] + r0[1] * u[1] + r0[2] * u[2]);
  arc.sign = (sweep >= 0) ? 1.0f : -1.0f;
  arc.L = L;
  arc.s = 0.0f;
  arc.feed = 0.0f;
  arc.V = V;
  arc.A = A;
  arc.J = J;
  arc.tAcc = tAcc;
  arc.tCruise = tCruise;
  arc.t = 0.0f;
  arc.stepDelayUs = MAX_STEP_DELAY_US;
  arc.lastStepUs = micros();

  // Auto-enable the participating motors.
  if (dx != 0 && !motorEnabled[0]) enableMotor(0);
  if (dy != 0 && !motorEnabled[1]) enableMotor(1);
  if (dz != 0 && !motorEnabled[2]) enableMotor(2);

  // Log.
  printTimestamp();
  Serial.print(F("  ARC-START  L=")); Serial.print(L, 1);
  Serial.print(F(" R=")); Serial.print(R, 1);
  Serial.print(F(" sweep=")); Serial.print(sweep * 180.0f / PI, 1);
  Serial.print(F(" V=")); Serial.print(V, 0);
  Serial.println();
  return true;
}

static void arcStep() {
  // Advance time and recompute the S-curve feedrate.
  arc.t += (float)arc.stepDelayUs / 1000000.0f;
  float t = arc.t;
  float v;
  if (t <= arc.tAcc) {
    v = sVelAt(t, arc.V, arc.A, arc.J);
  } else if (t <= arc.tAcc + arc.tCruise) {
    v = arc.V;
  } else {
    float dt = t - (arc.tAcc + arc.tCruise);
    v = sVelAt(arc.tAcc - dt, arc.V, arc.A, arc.J);
  }
  arc.feed = v;

  // Integrate path position.
  arc.s += v * ((float)arc.stepDelayUs / 1000000.0f);
  if (arc.s >= arc.L) {
    arcFinish();
    return;
  }

  // DDA: pulse each axis that crosses its next step boundary.
  float phi = arc.alpha + arc.sign * (arc.s / arc.R);
  float cp = cosf(phi), sp = sinf(phi);
  for (uint8_t i = 0; i < 3; i++) {
    float target = arc.center[i] + arc.R * (arc.u[i] * cp + arc.v[i] * sp);
    int32_t tSteps = (int32_t)lroundf(target);
    if (tSteps != motorPosition[i]) {
      digitalWrite(motorStepPin(i), HIGH);
      delayMicroseconds(STEP_PULSE_US);
      digitalWrite(motorStepPin(i), LOW);
      motorPosition[i] = tSteps;
    }
  }

  // Next step delay from current feedrate.
  float delayUs = 1000000.0f / (arc.feed > 1.0f ? arc.feed : 1.0f);
  if (delayUs < MIN_STEP_DELAY_US) delayUs = MIN_STEP_DELAY_US;
  if (delayUs > MAX_STEP_DELAY_US) delayUs = MAX_STEP_DELAY_US;
  arc.stepDelayUs = (uint32_t)delayUs;
}

static void arcFinish() {
  arc.active = false;
  // Snap all axes to the exact endpoint.
  float phi = arc.alpha + arc.sign * (arc.L / arc.R);
  float cp = cosf(phi), sp = sinf(phi);
  for (uint8_t i = 0; i < 3; i++) {
    float target = arc.center[i] + arc.R * (arc.u[i] * cp + arc.v[i] * sp);
    motorPosition[i] = (int32_t)lroundf(target);
  }

  printTimestamp();
  Serial.println(F("  GROUP-DONE  (all axes)"));
  Serial.print(F("  Final positions:"));
  for (uint8_t i = 0; i < 3; i++) {
    Serial.print(F("  M")); Serial.print(i);
    Serial.print('=');      Serial.print(motorPosition[i]);
    Serial.print(F(" steps  (")); printAngle(motorPosition[i]); Serial.print(')');
  }
  Serial.println();
}

static void arcAbort() {
  arc.active = false;
}

// ---------------------------------------------------------------------------
//  CONTINUOUS-ACCEL ENGINE  (G4, never stops)
// ---------------------------------------------------------------------------

static bool contMoveStart(float ax, float ay, float az,
                          float vx, float vy, float vz, float dt) {
  // Auto-enable all motors.
  for (uint8_t i = 0; i < 3; i++) if (!motorEnabled[i]) enableMotor(i);

  cont.active = true;
  cont.acc[0] = ax; cont.acc[1] = ay; cont.acc[2] = az;
  cont.vel[0] = vx; cont.vel[1] = vy; cont.vel[2] = vz;
  cont.frac[0] = 0.0f; cont.frac[1] = 0.0f; cont.frac[2] = 0.0f;
  cont.dt = dt;
  cont.t = 0.0f;
  // Start stepping at the cadence implied by the carried velocity, so the
  // motor continues smoothly from the previous segment (no slow start).
  float maxv = 0.0f;
  for (uint8_t i = 0; i < 3; i++) {
    float av = fabsf(cont.vel[i]);
    if (av > maxv) maxv = av;
  }
  float delayUs = 1000000.0f / (maxv > 1.0f ? maxv : 1.0f);
  if (delayUs < MIN_STEP_DELAY_US) delayUs = MIN_STEP_DELAY_US;
  if (delayUs > MAX_STEP_DELAY_US) delayUs = MAX_STEP_DELAY_US;
  cont.stepDelayUs = (uint32_t)delayUs;
  // Prime the timer so the first step happens immediately (the motor is
  // already moving from the previous segment).
  cont.lastStepUs = micros() - cont.stepDelayUs;
  return true;
}

static void contStep() {
  float dtStep = (float)cont.stepDelayUs / 1000000.0f;
  cont.t += dtStep;
  if (cont.t >= cont.dt) {
    contFinish();
    return;
  }

  // Integrate velocity and position for each axis; pulse on step boundary.
  for (uint8_t i = 0; i < 3; i++) {
    cont.vel[i] += cont.acc[i] * dtStep;
    cont.frac[i] += cont.vel[i] * dtStep;
    int32_t steps = (int32_t)cont.frac[i];   // whole steps accumulated
    if (steps != 0) {
      cont.frac[i] -= (float)steps;
      // Set the direction pin from the sign of the current velocity BEFORE
      // pulsing.  Without this the continuous engine always drives the same
      // physical direction regardless of the commanded / reversed velocity,
      // so an oscillating command accumulates as one-way over-travel.
      digitalWrite(motorDirPin(i), (cont.vel[i] < 0.0f) ? HIGH : LOW);
      delayMicroseconds(1);                    // allow DIR to settle
      int32_t target = motorPosition[i] + steps;
      digitalWrite(motorStepPin(i), HIGH);
      delayMicroseconds(STEP_PULSE_US);
      digitalWrite(motorStepPin(i), LOW);
      motorPosition[i] = target;
    }
  }

  // Step cadence from the fastest-moving axis.
  float maxv = 0.0f;
  for (uint8_t i = 0; i < 3; i++) {
    float av = fabsf(cont.vel[i]);
    if (av > maxv) maxv = av;
  }
  float delayUs = 1000000.0f / (maxv > 1.0f ? maxv : 1.0f);
  if (delayUs < MIN_STEP_DELAY_US) delayUs = MIN_STEP_DELAY_US;
  if (delayUs > MAX_STEP_DELAY_US) delayUs = MAX_STEP_DELAY_US;
  cont.stepDelayUs = (uint32_t)delayUs;
}

static void contFinish() {
  cont.active = false;
  // Chain the next queued G4 command immediately so the motor keeps stepping
  // with no stop between segments.  The executor sends commands ahead (window),
  // so the queue usually has the next segment ready.
  if (!estopActive && queueCount > 0) {
    const char *next = queueBuffer[queueTail];
    if ((next[0] == 'G' || next[0] == 'g') && next[1] == '4') {
      char cmd[SERIAL_BUF_SIZE];
      if (queuePop(cmd, SERIAL_BUF_SIZE)) {
        processCommand(cmd);
      }
    }
  }
  printTimestamp();
  Serial.println(F("  GROUP-DONE  (all axes)"));
}

static void contAbort() {
  cont.active = false;
}

// ---------------------------------------------------------------------------
//  STEP MOTOR  (called once per step per motor from main loop)
// ---------------------------------------------------------------------------

static void motorStep(uint8_t m) {
  if (!mv[m].active) return;

  // Generate step pulse
  uint8_t sp = motorStepPin(m);
  digitalWrite(sp, HIGH);
  delayMicroseconds(STEP_PULSE_US);
  digitalWrite(sp, LOW);

  // Update position
  if (mv[m].dir) motorPosition[m]++; else motorPosition[m]--;

  uint32_t n = ++mv[m].stepCount;

  // Check for move completion on this motor
  if (n >= mv[m].totalSteps) {
    motorFinish(m);
    return;
  }

  // --- Compute next step delay (trapezoidal profile) ---
  uint32_t delayUs;

  if (n < mv[m].accelEndStep) {
    // Acceleration phase
    float d = mv[m].c0 * (sqrtf(n + 1) - sqrtf(n));
    delayUs = (uint32_t)d;
    if (delayUs < mv[m].minDelayUs) delayUs = mv[m].minDelayUs;
  } else if (n < mv[m].decelStart) {
    // Cruise phase
    delayUs = mv[m].minDelayUs;
  } else {
    // Deceleration phase (mirror of acceleration)
    uint32_t r = mv[m].totalSteps - n;
    float d = mv[m].c0 * (sqrtf(r + 1) - sqrtf(r));
    delayUs = (uint32_t)d;
    if (delayUs < mv[m].minDelayUs)  delayUs = mv[m].minDelayUs;
    if (delayUs > MAX_STEP_DELAY_US) delayUs = MAX_STEP_DELAY_US;
  }

  mv[m].stepDelayUs = delayUs;
}

// ---------------------------------------------------------------------------
//  MOTOR FINISH - called when a single motor's move completes
// ---------------------------------------------------------------------------

static void motorFinish(uint8_t m) {
  mv[m].active = false;
  delayMicroseconds(500);  // settling time

  printTimestamp();
  Serial.print(F("  DONE  M")); Serial.print(m);
  Serial.print(F("  pos="));    Serial.print(motorPosition[m]);
  Serial.print(F(" steps  (")); printAngle(motorPosition[m]); Serial.println(')');

  // --- Group-move completion check ---
  if (groupMoveActive) {
    groupDoneMask |= (1 << m);

    if (groupDoneMask == groupStartedMask) {
      // All motors in the group have finished
      groupMoveActive  = false;
      groupStartedMask = 0;
      groupDoneMask    = 0;

      printTimestamp();
      Serial.println(F("  GROUP-DONE  (all axes)"));
      Serial.print(F("  Final positions:"));
      for (uint8_t i = 0; i < 3; i++) {
        Serial.print(F("  M")); Serial.print(i);
        Serial.print('=');      Serial.print(motorPosition[i]);
        Serial.print(F(" steps  (")); printAngle(motorPosition[i]); Serial.print(')');
      }
      Serial.println();
    }
  }
}

// ---------------------------------------------------------------------------
//  COMMAND QUEUE - circular buffer
// ---------------------------------------------------------------------------

static bool queuePush(const char *cmd) {
  if (cmd[0] == '!') { emergencyStop(); return true; }

  if (queueCount >= QUEUE_CAPACITY) return false;

  uint8_t len = strlen(cmd);
  if (len >= SERIAL_BUF_SIZE) len = SERIAL_BUF_SIZE - 1;

  memcpy(queueBuffer[queueHead], cmd, len);
  queueBuffer[queueHead][len] = '\0';

  queueHead = (queueHead + 1) % QUEUE_CAPACITY;
  queueCount++;
  return true;
}

static bool queuePop(char *out, uint8_t maxLen) {
  if (queueCount == 0) return false;

  const char *src = queueBuffer[queueTail];
  uint8_t len = strlen(src);
  if (len >= maxLen) len = maxLen - 1;

  memcpy(out, src, len);
  out[len] = '\0';

  queueTail = (queueTail + 1) % QUEUE_CAPACITY;
  queueCount--;
  return true;
}

static void clearQueue() {
  queueHead  = 0;
  queueTail  = 0;
  queueCount = 0;
}

static bool anyMotorActive() {
  return cont.active || arc.active || mv[0].active || mv[1].active || mv[2].active;
}

// ---------------------------------------------------------------------------
//  OUTPUT HELPERS
// ---------------------------------------------------------------------------

static void printTimestamp() {
  uint32_t ms = millis();
  uint32_t s  = ms / 1000;
  uint32_t m  = s / 60;
  uint32_t h  = m / 60;

  char buf[16];
  sprintf_P(buf, PSTR("[%02lu:%02lu:%02lu.%03lu]"),
            h % 100, m % 60, s % 60, ms % 1000);
  Serial.print(buf);
}

static void printMotorState(uint8_t m) {
  Serial.print(F("  M")); Serial.print(m);
  Serial.print(F(": en=")); Serial.print(motorEnabled[m] ? '1' : '0');
  Serial.print(F("  pos=")); Serial.print(motorPosition[m]);
  Serial.print(F(" steps  (")); printAngle(motorPosition[m]); Serial.print(')');
  Serial.print(F("  moving=")); Serial.println(mv[m].active ? 'Y' : 'N');
}

static void printAngle(int32_t steps) {
  Serial.print((float)steps / STEPS_PER_DEGREE, 2);
  Serial.print(F("deg"));
}

static void printReport(const __FlashStringHelper *msg) {
  printTimestamp();
  Serial.print(' ');
  Serial.println(msg);
}
