/*
 * ╔══════════════════════════════════════════════════════════════╗
 * ║  ESP32 Robot Car — PRODUCTION FIRMWARE v3.0                 ║
 * ║  Board   : ESP32 DevKit V1 (DOIT or compatible)             ║
 * ║  Driver  : TB6612FNG                                        ║
 * ║  Core    : Arduino-ESP32 v3.x  (ledcAttach — no deprecated) ║
 * ╠══════════════════════════════════════════════════════════════╣
 * ║  MOTOR WIRING (v3 CORRECTED)                                ║
 * ║  AO1/AO2 (GPIO25/AIN1/AIN2) → RIGHT motor                  ║
 * ║  BO1/BO2 (GPIO27/BIN1/BIN2) → LEFT  motor                  ║
 * ╠══════════════════════════════════════════════════════════════╣
 * ║  STICK MAPPING (v3)                                         ║
 * ║  RIGHT stick Y (RY, byte[4]) → Main throttle (fwd/rev)     ║
 * ║  RIGHT stick X (RX, byte[3]) → Drift assist / fine steer   ║
 * ║  LEFT  stick X (LX, byte[1]) → Main steering (left/right)  ║
 * ║  LEFT  stick Y (LY, byte[2]) → Spin control (tank rotate)  ║
 * ╠══════════════════════════════════════════════════════════════╣
 * ║  UDP PACKET (8 bytes — UNCHANGED)                           ║
 * ║  [0] 0xAA  magic                                            ║
 * ║  [1] LX    left  stick X   0–255                            ║
 * ║  [2] LY    left  stick Y   0–255                            ║
 * ║  [3] RX    right stick X   0–255                            ║
 * ║  [4] RY    right stick Y   0–255                            ║
 * ║  [5] Buttons bitmask                                        ║
 * ║  [6] Mode  lo-nibble=drive  hi-nibble=dpad                  ║
 * ║  [7] XOR checksum bytes 0–6                                 ║
 * ╠══════════════════════════════════════════════════════════════╣
 * ║  BUTTON MAP                                                  ║
 * ║  A(0x01) Normal  B(0x02) Sport  X(0x04) Drift               ║
 * ║  Y(0x08) Turbo   LB(0x10) SpinL  RB(0x20) SpinR            ║
 * ║  Start(0x40) Boost  Back(0x80) Path rec/replay              ║
 * ║  D-pad Up=Circle  Left=Square  Down=Triangle  Right=Auto    ║
 * ╚══════════════════════════════════════════════════════════════╝
 */

#include <WiFi.h>
#include <WiFiUdp.h>
#include <math.h>
// ───────── GLOBAL TYPES (ADD THIS AT TOP) ─────────
typedef struct {
    float right;
    float left;
} MotorOut;

// ═══════════════════════════════════════════════════════════════
//  NETWORK  ← edit before upload
// ═══════════════════════════════════════════════════════════════
static const char*    WIFI_SSID     = "Samsung s24 ultra";
static const char*    WIFI_PASSWORD = "10101010";
static const uint16_t UDP_PORT      = 5005;

// ═══════════════════════════════════════════════════════════════
//  PIN ASSIGNMENTS
//  A-channel controls RIGHT motor
//  B-channel controls LEFT  motor
// ═══════════════════════════════════════════════════════════════
#define PIN_PWMA   25   // RIGHT motor PWM
#define PIN_AIN1   18   // RIGHT motor dir 1
#define PIN_AIN2   19   // RIGHT motor dir 2
#define PIN_PWMB   27   // LEFT  motor PWM
#define PIN_BIN1   26   // LEFT  motor dir 1
#define PIN_BIN2    4   // LEFT  motor dir 2
#define PIN_STBY   23   // TB6612 standby (HIGH = active)

// Per-motor direction invert (flip if motor runs backwards without re-wiring)
#define RIGHT_MOTOR_INVERT  false
#define LEFT_MOTOR_INVERT   false

// ═══════════════════════════════════════════════════════════════
//  PWM (Arduino-ESP32 v3.x — ledcAttach, no channel arg)
// ═══════════════════════════════════════════════════════════════
#define PWM_FREQ        20000   // 20 kHz — inaudible
#define PWM_RESOLUTION      8   // 8-bit → 0–255

// ═══════════════════════════════════════════════════════════════
//  CONTROL CONSTANTS
// ═══════════════════════════════════════════════════════════════
// Input pipeline
#define DEADZONE_BASE       0.08f   // base deadzone radius
#define DEADZONE_NOISE      0.03f   // noise floor added to deadzone
#define TRUE_ZERO_LOCK      0.04f   // clamp residual below this to exactly 0
#define LOWPASS_ALPHA       0.22f   // IIR coefficient (lower = smoother)

// Spin mode: LY weight blended against steering when |LY| is significant
#define SPIN_THRESHOLD      0.10f   // LY must exceed this to engage spin mode
#define SPIN_BLEND          0.80f   // how much spin overrides steering (0–1)

// Drift assist: RX adds to steering when drift mode active
#define DRIFT_RX_WEIGHT     0.40f   // RX contribution in drift mode

// Boost
#define BOOST_DURATION_MS    800

// Failsafe
#define FAILSAFE_MS          300

// Path replay
#define PATH_MAX_FRAMES      300    // 3 s @ 100 Hz

// ═══════════════════════════════════════════════════════════════
//  ENUMS
// ═══════════════════════════════════════════════════════════════
enum DriveMode   { MODE_NORMAL=0, MODE_SPORT, MODE_DRIFT, MODE_TURBO, MODE_HYBRID };
enum MacroType   { MACRO_NONE=0,  MACRO_CIRCLE, MACRO_SQUARE,
                   MACRO_TRIANGLE, MACRO_FIGURE8, MACRO_SPIN360 };

// ═══════════════════════════════════════════════════════════════
//  PARAMETER TABLE — one row per drive mode
// ═══════════════════════════════════════════════════════════════
struct ModeParams {
    float speedScale;     // overall motor output cap
    float steerScale;     // steering sensitivity
    float spinScale;      // LY (spin) sensitivity
    float rampRate;       // speed change per 10ms control tick
    float steerExp;       // steering curve exponent (<1 = aggressive low-end)
    float driftYaw;       // yaw amplification multiplier (drift mode)
    float rxWeight;       // RX drift-assist weight
    const char* name;
};

//                      spd    str    spin   ramp   exp    yaw    rx     name
static const ModeParams MODES[] = {
  /* NORMAL  */ { 0.65f, 0.70f, 0.60f, 0.10f, 0.70f, 0.00f, 0.00f, "NORMAL"  },
  /* SPORT   */ { 0.85f, 0.88f, 0.75f, 0.18f, 0.60f, 0.00f, 0.00f, "SPORT"   },
  /* DRIFT   */ { 0.78f, 1.00f, 0.80f, 0.30f, 0.45f, 0.35f, DRIFT_RX_WEIGHT, "DRIFT" },
  /* TURBO   */ { 1.00f, 1.00f, 1.00f, 0.22f, 0.55f, 0.00f, 0.00f, "TURBO"   },
  /* HYBRID  */ { 0.72f, 0.80f, 0.65f, 0.14f, 0.65f, 0.10f, 0.15f, "HYBRID"  },
};

// ═══════════════════════════════════════════════════════════════
//  STATE
// ═══════════════════════════════════════════════════════════════
WiFiUDP udp;
portMUX_TYPE gMux = portMUX_INITIALIZER_UNLOCKED;

// Processed axes (written by UDP task, read by control task)
volatile float gThrottle  = 0.0f;   // from RY
volatile float gRX        = 0.0f;   // from RX
volatile float gSteering  = 0.0f;   // from LX
volatile float gSpinAxis  = 0.0f;   // from LY

volatile uint8_t  gButtons      = 0;
volatile uint8_t  gRawMode      = 0;   // lo nibble of mode byte
volatile uint8_t  gDpad         = 0;   // hi nibble of mode byte

volatile unsigned long gLastPacketMs = 0;
volatile bool          gFailsafe     = true;
volatile uint32_t      gPktCount     = 0;

// Filter state
float gFiltThrottle = 0.0f;
float gFiltRX       = 0.0f;
float gFiltSteering = 0.0f;
float gFiltSpin     = 0.0f;

// Drive
DriveMode      gMode        = MODE_NORMAL;
bool           gBoostActive = false;
unsigned long  gBoostEndMs  = 0;

// Motor ramp
float gCurRight = 0.0f, gTgtRight = 0.0f;
float gCurLeft  = 0.0f, gTgtLeft  = 0.0f;

// Macro
MacroType      gMacroType   = MACRO_NONE;
bool           gMacroActive = false;
uint8_t        gMacroStep   = 0;
unsigned long  gMacroMs     = 0;

// Auto demo
bool           gAutoDemo    = false;
uint8_t        gAutoStep    = 0;
unsigned long  gAutoMs      = 0;

// Path record / replay
bool           gRecording   = false;
bool           gReplaying   = false;
struct PathFrame { float right; float left; };
PathFrame      gPathBuf[PATH_MAX_FRAMES];
uint16_t       gPathLen     = 0;
uint16_t       gReplayIdx   = 0;
unsigned long  gReplayMs    = 0;

// Debug
unsigned long  gDebugMs     = 0;
uint32_t       gPPS         = 0;

// Back button edge detect
bool gLastBackBtn = false;

// ═══════════════════════════════════════════════════════════════
//  SECTION 1 — MOTOR HARDWARE
//  A-channel = RIGHT motor
//  B-channel = LEFT  motor
// ═══════════════════════════════════════════════════════════════
void motorInit() {
    pinMode(PIN_STBY, OUTPUT);
    digitalWrite(PIN_STBY, HIGH);
    pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
    pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
    // ESP32 Core v3.x — no channel argument
    ledcAttach(PIN_PWMA, PWM_FREQ, PWM_RESOLUTION);
    ledcAttach(PIN_PWMB, PWM_FREQ, PWM_RESOLUTION);
}

// speed: -1.0 (reverse) … 0 (brake) … +1.0 (forward)
static void driveRight(float speed) {
    if (RIGHT_MOTOR_INVERT) speed = -speed;
    speed = constrain(speed, -1.0f, 1.0f);
    uint8_t pwm = (uint8_t)(fabsf(speed) * 255.0f);
    if      (speed > 0.0f) { digitalWrite(PIN_AIN1,HIGH); digitalWrite(PIN_AIN2,LOW);  }
    else if (speed < 0.0f) { digitalWrite(PIN_AIN1,LOW);  digitalWrite(PIN_AIN2,HIGH); }
    else                   { digitalWrite(PIN_AIN1,HIGH); digitalWrite(PIN_AIN2,HIGH); pwm=255; }
    ledcWrite(PIN_PWMA, pwm);
}

static void driveLeft(float speed) {
    if (LEFT_MOTOR_INVERT) speed = -speed;
    speed = constrain(speed, -1.0f, 1.0f);
    uint8_t pwm = (uint8_t)(fabsf(speed) * 255.0f);
    if      (speed > 0.0f) { digitalWrite(PIN_BIN1,HIGH); digitalWrite(PIN_BIN2,LOW);  }
    else if (speed < 0.0f) { digitalWrite(PIN_BIN1,LOW);  digitalWrite(PIN_BIN2,HIGH); }
    else                   { digitalWrite(PIN_BIN1,HIGH); digitalWrite(PIN_BIN2,HIGH); pwm=255; }
    ledcWrite(PIN_PWMB, pwm);
}

void motorStop() {
    driveRight(0.0f); driveLeft(0.0f);
    gCurRight=0; gTgtRight=0; gCurLeft=0; gTgtLeft=0;
}

// ═══════════════════════════════════════════════════════════════
//  SECTION 2 — INPUT PROCESSING
// ═══════════════════════════════════════════════════════════════

// Byte 0–255 → float -1.0…+1.0  (symmetric, centre at 127.5)
static inline float byteToAxis(uint8_t v) {
    return (v / 127.5f) - 1.0f;
}

// Deadzone: removes the band, re-maps remainder to 0…1, zero-locks residual
static float applyDeadzone(float v, float dz) {
    float absv = fabsf(v);
    float total = dz + DEADZONE_NOISE + TRUE_ZERO_LOCK;
    if (absv < total) return 0.0f;
    // Re-map [dz+noise .. 1] → [0 .. 1], preserve sign
    float scaled = (absv - dz - DEADZONE_NOISE) / (1.0f - dz - DEADZONE_NOISE);
    scaled = constrain(scaled, 0.0f, 1.0f);
    return (v > 0.0f) ? scaled : -scaled;
}

// First-order IIR low-pass
static inline float lowPass(float prev, float next, float alpha) {
    return prev + alpha * (next - prev);
}

// Sign-preserving power curve (exp < 1 = more sensitivity at low deflection)
static float curvePow(float v, float exp_) {
    return (v >= 0.0f) ? powf(v, exp_) : -powf(-v, exp_);
}

// Secondary hard zero lock after filtering
static inline float hardZero(float v) {
    return (fabsf(v) < TRUE_ZERO_LOCK) ? 0.0f : v;
}

void processAxes(uint8_t lxRaw, uint8_t lyRaw, uint8_t rxRaw, uint8_t ryRaw) {
    float dz = DEADZONE_BASE;

    // 1. byte → axis
    float thr = byteToAxis(ryRaw);   // RY = throttle
    float rx  = byteToAxis(rxRaw);   // RX = drift assist
    float str = byteToAxis(lxRaw);   // LX = steering
    float spn = byteToAxis(lyRaw);   // LY = spin

    // 2. deadzone
    thr = applyDeadzone(thr, dz);
    rx  = applyDeadzone(rx,  dz);
    str = applyDeadzone(str, dz);
    spn = applyDeadzone(spn, dz);

    // 3. low-pass filter
    gFiltThrottle = lowPass(gFiltThrottle, thr, LOWPASS_ALPHA);
    gFiltRX       = lowPass(gFiltRX,       rx,  LOWPASS_ALPHA);
    gFiltSteering = lowPass(gFiltSteering, str, LOWPASS_ALPHA);
    gFiltSpin     = lowPass(gFiltSpin,     spn, LOWPASS_ALPHA);

    // 4. hard zero lock — kills any filter residual
    gThrottle = hardZero(gFiltThrottle);
    gRX       = hardZero(gFiltRX);
    gSteering = hardZero(gFiltSteering);
    gSpinAxis = hardZero(gFiltSpin);
    // 🚨 HARD ZERO LOCK (FINAL FIX)
if (fabsf(gThrottle) < 0.15f) gThrottle = 0.0f;
if (fabsf(gSteering) < 0.15f) gSteering = 0.0f;
if (fabsf(gRX) < 0.15f) gRX = 0.0f;
if (fabsf(gSpinAxis) < 0.15f) gSpinAxis = 0.0f;
}

// ═══════════════════════════════════════════════════════════════
//  SECTION 3 — CONTROL MIXING
// ═══════════════════════════════════════════════════════════════

/*  mixDrive — produces right/left motor targets in -1..+1
 *
 *  Priority order when combining axes:
 *  1. If |LY| > SPIN_THRESHOLD → spin mode takes over (tank rotate)
 *  2. Otherwise: arcade mix of throttle (RY) + steering (LX)
 *     + drift assist from RX in drift/hybrid modes
 */


MotorOut mixDrive() {
    const ModeParams& m = MODES[gMode];

    float throttle = gThrottle * m.speedScale;
    float steering = gSteering * m.steerScale;
    float spin     = gSpinAxis  * m.spinScale;
    float rx       = gRX       * m.rxWeight;

    // Boost burst
    float boostMult = 1.0f;
    if (gBoostActive) {
        if (millis() < gBoostEndMs) boostMult = 1.0f / max(m.speedScale, 0.01f);
    else                        gBoostActive = false;
    }

    // Apply non-linear steering curve
    steering = curvePow(steering, m.steerExp);

    float right, left;

    // ── Spin mode: LY controls tank rotation ─────────────────
    if (fabsf(spin) > 0.4f) {
        // Blend: pure spin + residual forward component
        float spinFrac = min(fabsf(spin) / 1.0f, 1.0f) * SPIN_BLEND;
        float fwdFrac  = 1.0f - spinFrac;

        float spinRight = -spin;   // spin right → right motor reverse
        float spinLeft  =  spin;

        // Arcade component
        float arcRight = throttle - steering;
        float arcLeft  = throttle + steering;

        right = spinRight * spinFrac + arcRight * fwdFrac;
        left  = spinLeft  * spinFrac + arcLeft  * fwdFrac;
    }
    // ── Normal / drift arcade mix ─────────────────────────────
    else {
        // Drift: yaw amplification (proportional to throttle × steering)
        float yaw = m.driftYaw * steering * fabsf(throttle);

        // RX drift assist adds to steering
        float effectiveSteering = steering;
        if (fabsf(rx) > 0.2f) {
            effectiveSteering += rx;
        }

        right = (throttle - effectiveSteering - yaw) * boostMult;
        left  = (throttle + effectiveSteering + yaw) * boostMult;
    }

    // Normalise
    float maxV = max(fabsf(right), fabsf(left));
    if (maxV > 1.0f) { right /= maxV; left /= maxV; }

    // Hard zero lock on output
    if (fabsf(right) < TRUE_ZERO_LOCK) right = 0.0f;
    if (fabsf(left)  < TRUE_ZERO_LOCK) left  = 0.0f;

    return { right, left };
}

// ═══════════════════════════════════════════════════════════════
//  SECTION 4 — OUTPUT RAMP (anti-jerk, soft start/stop)
// ═══════════════════════════════════════════════════════════════

static float antiJerkRamp(float cur, float tgt, float rate) {
    // Direction reversal at speed → reduce ramp to avoid jerk
    if (cur * tgt < 0.0f && fabsf(cur) > 0.40f) rate *= 0.35f;
    float diff = tgt - cur;
    if (fabsf(diff) <= rate) return tgt;
    return cur + (diff > 0.0f ? rate : -rate);
}

void applyRamp() {
    float rate = MODES[gMode].rampRate;
    gCurRight = antiJerkRamp(gCurRight, gTgtRight, rate);
    gCurLeft  = antiJerkRamp(gCurLeft,  gTgtLeft,  rate);

    // Final hard zero before hardware write — eliminates ramp residual creep
    float outR = (fabsf(gCurRight) < TRUE_ZERO_LOCK) ? 0.0f : gCurRight;
    float outL = (fabsf(gCurLeft)  < TRUE_ZERO_LOCK) ? 0.0f : gCurLeft;

    driveRight(outR);
    driveLeft(outL);
}

// ═══════════════════════════════════════════════════════════════
//  SECTION 5 — MACROS
// ═══════════════════════════════════════════════════════════════

struct MacroStep { float right; float left; uint32_t ms; };

static const MacroStep SEQ_CIRCLE[]   = { { 0.70f,  0.25f, 3500 } };
static const MacroStep SEQ_SQUARE[]   = {
    { 0.60f,  0.60f,  500 }, { 0.60f, -0.60f,  420 },
    { 0.60f,  0.60f,  500 }, { 0.60f, -0.60f,  420 },
    { 0.60f,  0.60f,  500 }, { 0.60f, -0.60f,  420 },
    { 0.60f,  0.60f,  500 }, { 0.60f, -0.60f,  420 },
};
static const MacroStep SEQ_TRIANGLE[] = {
    { 0.60f,  0.60f,  500 }, { 0.60f, -0.60f,  540 },
    { 0.60f,  0.60f,  500 }, { 0.60f, -0.60f,  540 },
    { 0.60f,  0.60f,  500 }, { 0.60f, -0.60f,  540 },
};
static const MacroStep SEQ_FIGURE8[]  = {
    { 0.65f,  0.20f, 1200 }, { 0.65f, -0.20f, 1200 },
};
static const MacroStep SEQ_SPIN360[]  = { { 0.80f, -0.80f,  920 } };

struct MacroSeq { const MacroStep* steps; uint8_t len; };
static const MacroSeq MACROS[] = {
    { nullptr,       0 },
    { SEQ_CIRCLE,   1  },
    { SEQ_SQUARE,   8  },
    { SEQ_TRIANGLE, 6  },
    { SEQ_FIGURE8,  2  },
    { SEQ_SPIN360,  1  },
};

void startMacro(MacroType t) {
    gMacroType   = t;
    gMacroActive = true;
    gMacroStep   = 0;
    gMacroMs     = millis();
    gAutoDemo    = false;
    gReplaying   = false;
    Serial.printf("[MACRO] Start %s\n", MACROS[t].steps ? "ok" : "none");
}

bool runMacro() {
    if (!gMacroActive || gMacroType == MACRO_NONE) return false;
    const MacroSeq& seq = MACROS[gMacroType];
    if (gMacroStep >= seq.len) { gMacroActive = false; motorStop(); return false; }

    const MacroStep& s = seq.steps[gMacroStep];
    gTgtRight = s.right;
    gTgtLeft  = s.left;
    if (millis() - gMacroMs >= s.ms) { gMacroStep++; gMacroMs = millis(); }
    return true;
}

// ═══════════════════════════════════════════════════════════════
//  SECTION 6 — AUTONOMOUS DEMO
// ═══════════════════════════════════════════════════════════════

static const MacroStep AUTO_SEQ[] = {
    { 0.55f,  0.55f,  700 },
    { 0.60f,  0.15f,  800 },
    { 0.55f,  0.55f,  700 },
    { 0.15f,  0.60f,  800 },
    { 0.80f, -0.80f,  600 },
    { 0.00f,  0.00f,  400 },
};
static const uint8_t AUTO_LEN = 6;

bool runAutoDemo() {
    if (!gAutoDemo) return false;
    if (gAutoStep >= AUTO_LEN) gAutoStep = 0;
    const MacroStep& s = AUTO_SEQ[gAutoStep];
    gTgtRight = s.right;
    gTgtLeft  = s.left;
    if (millis() - gAutoMs >= s.ms) { gAutoStep++; gAutoMs = millis(); }
    return true;
}

// ═══════════════════════════════════════════════════════════════
//  SECTION 7 — PATH RECORD / REPLAY
// ═══════════════════════════════════════════════════════════════

void pathRecord() {
    if (!gRecording) return;
    if (gPathLen >= PATH_MAX_FRAMES) { gRecording = false; Serial.println("[PATH] Buffer full"); return; }
    gPathBuf[gPathLen++] = { gTgtRight, gTgtLeft };
}

bool runReplay() {
    if (!gReplaying) return false;
    if (gReplayIdx >= gPathLen) { gReplaying = false; motorStop(); return false; }
    if (millis() - gReplayMs >= 10) {
        gTgtRight  = gPathBuf[gReplayIdx].right;
        gTgtLeft   = gPathBuf[gReplayIdx].left;
        gReplayIdx++;
        gReplayMs  = millis();
    }
    return true;
}

// ═══════════════════════════════════════════════════════════════
//  SECTION 8 — PACKET PROCESSING
// ═══════════════════════════════════════════════════════════════

void processPacket(const uint8_t* buf, int len) {
    if (len < 8 || buf[0] != 0xAA) return;

    uint8_t chk = 0;
    for (int i = 0; i < 7; i++) chk ^= buf[i];
    if (chk != buf[7]) { Serial.println("[WARN] Bad checksum"); return; }

    // ── Unpack ─────────────────────────────────────────────
    uint8_t lxRaw = buf[1];
    uint8_t lyRaw = buf[2];
    uint8_t rxRaw = buf[3];
    uint8_t ryRaw = buf[4];
    uint8_t btns  = buf[5];
    uint8_t dmode = buf[6] & 0x0F;   // drive mode nibble
    uint8_t dpad  = (buf[6] >> 4) & 0x0F;

    gLastPacketMs = millis();
    gFailsafe     = false;
    gPktCount++;

    // ── Full input pipeline ────────────────────────────────
    processAxes(lxRaw, lyRaw, rxRaw, ryRaw);

    // ── Mode select ────────────────────────────────────────
    if (btns & 0x01) gMode = MODE_NORMAL;
    if (btns & 0x02) gMode = MODE_SPORT;
    if (btns & 0x04) gMode = MODE_DRIFT;
    if (btns & 0x08) gMode = MODE_TURBO;
    if (dmode == 4)  gMode = MODE_HYBRID;

    // ── Boost ──────────────────────────────────────────────
    if (btns & 0x40) { gBoostActive = true; gBoostEndMs = millis() + BOOST_DURATION_MS; }

    // ── Spin buttons (override everything) ─────────────────
    if (btns & 0x10) { gTgtRight = -0.80f; gTgtLeft =  0.80f; return; }
    if (btns & 0x20) { gTgtRight =  0.80f; gTgtLeft = -0.80f; return; }

    // ── Path record / replay (Back button, edge-detect) ────
    bool backNow = (btns & 0x80) != 0;
    if (backNow && !gLastBackBtn) {
        if (!gRecording && !gReplaying) {
            gRecording = true; gPathLen = 0;
            Serial.println("[PATH] Recording");
        } else if (gRecording) {
            gRecording = false;
            Serial.printf("[PATH] Saved %u frames\n", gPathLen);
        } else {
            gReplaying = false; motorStop();
            Serial.println("[PATH] Replay stopped");
        }
    }
    // Second press after stopped → start replay
    if (!backNow && gLastBackBtn && !gRecording && gPathLen > 0 && !gReplaying) {
        gReplaying = true; gReplayIdx = 0; gReplayMs = millis();
        Serial.printf("[PATH] Replay start (%u frames)\n", gPathLen);
    }
    gLastBackBtn = backNow;

    // ── D-pad macros / auto ────────────────────────────────
    if (dpad & 0x01) startMacro(MACRO_CIRCLE);
    if (dpad & 0x02) startMacro(MACRO_SQUARE);
    if (dpad & 0x04) startMacro(MACRO_TRIANGLE);
    if (dpad & 0x08) {
        gAutoDemo = !gAutoDemo;
        gAutoStep = 0; gAutoMs = millis();
        gMacroActive = false;
    }

    // ── Normal drive (only when no macro/replay/auto) ──────
    if (!gMacroActive && !gReplaying && !gAutoDemo) {
        MotorOut out = mixDrive();
        if (fabsf(out.right) < 0.2f && fabsf(out.left) < 0.2f) {
            gTgtRight = 0;
            gTgtLeft  = 0;
            } 
        else {
            gTgtRight = out.right;
            gTgtLeft  = out.left;
        }
        pathRecord();
    }
}

// ═══════════════════════════════════════════════════════════════
//  SECTION 9 — FreeRTOS TASKS
// ═══════════════════════════════════════════════════════════════

void taskUDP(void*) {
    uint8_t buf[32];
    for (;;) {
        int sz = udp.parsePacket();
        if (sz > 0) processPacket(buf, udp.read(buf, sizeof(buf)));
        vTaskDelay(pdMS_TO_TICKS(2));   // 500 Hz poll
    }
}

void taskControl(void*) {
    TickType_t last = xTaskGetTickCount();
    for (;;) {
        // Failsafe
        if (!gFailsafe && millis() - gLastPacketMs > FAILSAFE_MS) {
            gFailsafe = true; motorStop();
            Serial.println("[FAILSAFE] Signal lost — motors stopped");
        }

        if (!gFailsafe) {
            if (!runMacro()) { if (!runAutoDemo()) runReplay(); }
            applyRamp();
        }

        // Debug 1 Hz
        unsigned long now = millis();
        if (now - gDebugMs >= 1000) {
            gPPS = gPktCount; gPktCount = 0; gDebugMs = now;
            Serial.printf(
                "[DBG] PPS:%u  Thr:%+.2f  Str:%+.2f  RX:%+.2f  Spn:%+.2f"
                "  R:%+.2f L:%+.2f  Mode:%s  FS:%s  Rec:%s  Rep:%s  IP:%s\n",
                gPPS,
                (float)gThrottle, (float)gSteering,
                (float)gRX,      (float)gSpinAxis,
                gCurRight, gCurLeft,
                MODES[gMode].name,
                gFailsafe  ? "ACTIVE" : "ok",
                gRecording ? "YES"    : "no",
                gReplaying ? "YES"    : "no",
                WiFi.isConnected() ? WiFi.localIP().toString().c_str() : "disconnected"
            );
        }

        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));   // 100 Hz
    }
}

// ═══════════════════════════════════════════════════════════════
//  SETUP & LOOP
// ═══════════════════════════════════════════════════════════════

void setup() {
    Serial.begin(115200);
    delay(300);
    Serial.println("\n╔══════════════════════════════════════╗");
    Serial.println("║  ESP32 Robot Car  v3.0 — Production  ║");
    Serial.println("║  RIGHT motor = A-channel             ║");
    Serial.println("║  LEFT  motor = B-channel             ║");
    Serial.println("╚══════════════════════════════════════╝");

    motorInit();
    motorStop();

    Serial.printf("[WiFi] Connecting to %s", WIFI_SSID);
    WiFi.mode(WIFI_STA);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED) {
        if (millis() - t0 > 20000) { Serial.println("\n[WiFi] Timeout — reboot"); ESP.restart(); }
        delay(500); Serial.print(".");
    }
    Serial.print("\n[WiFi] IP: ");
    Serial.println(WiFi.localIP());   // <<< paste this into Python --ip

    udp.begin(UDP_PORT);
    Serial.printf("[UDP] Port %u ready\n", UDP_PORT);

    gLastPacketMs = millis();

    xTaskCreatePinnedToCore(taskUDP,     "UDP",  4096, nullptr, 2, nullptr, 0);
    xTaskCreatePinnedToCore(taskControl, "CTRL", 4096, nullptr, 1, nullptr, 1);

    Serial.println("[OK] Ready — waiting for controller");
}

void loop() { vTaskDelay(pdMS_TO_TICKS(1000)); }
