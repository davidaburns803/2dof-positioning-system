// track.cpp — inner loop for vision-guided tracking (ESP32, 100 Hz).
//
// Signal chain, every 10 ms:
//
//   goal (latest T from laptop, deg)
//     -> coupled tracking limiter: carries the goal's velocity (no lag on smooth paths),
//        one speed/accel limit on the (yaw, tilt) VECTOR so both axes stay in sync, brakes
//        early and never steps past a stationary goal.
//     -> command position + command velocity (per axis)
//     -> per-axis control:  pwm = FF(vCmd) + kp*(cmd - pos) + kd*(vCmd - vMeas)
//          FF = friction + back-EMF feedforward from the startup characterization (K).
//          It supplies the PWM needed to move at vCmd, so kp only corrects small errors
//          instead of needing big lag to build up drive.
//          Friction part fades in over the first FRICTION_BLEND_DPS of command speed, so it
//          doesn't shove the motor past the goal at the very end of a move.
//     -> settle / park logic (only once the command has stopped moving):
//          |err| <= tol, or crossed the target within exitTol -> motor off, parked
//          parked and |err| <= exitTol -> stay parked (no hunting on a static target)
//          stuck (encoder unchanged) while settling -> push ramps up a little per tick
//            (stiction boost) until it breaks away, so no humming + steady-state error
//          while the command moves, the axis never parks (no stop-start stutter)
//
// Laptop -> ESP32 (one command per line):
//   T yaw tilt [vyaw vtilt]           goal (deg) + goal velocity (deg/s), streamed 100 Hz
//   H                                 hold: motors off, drop goal
//   L 0|1                             laser
//   Z                                 zero encoders at current pose
//   G Y|P kp kd tol exitTol pwmMin pwmMax       gains (counts, PWM units)
//   R vmax accel                      vector slew limits, deg/s and deg/s^2
//   F Y|P f0pos kvpos f0neg kvneg     feedforward, PWM and PWM per (count/s)
//   K                                 characterize both motors (moves each axis out and back)
//   X yawPlay tiltPlay takeupDps      gear backlash (deg) and how fast to cross it on reversal
//   W ms                              watchdog, 0 = off
//   ?                                 ping
//   yaw tilt                          plain numbers = T (serial monitor testing)
//
// ESP32 -> laptop:
//   P y t gy gt cy ct vy vt uy ut settled sat     100 Hz telemetry:
//      y,t   encoder angle (deg)        gy,gt goal (deg)
//      cy,ct slewed command (deg)       vy,vt command velocity (deg/s)
//      uy,ut PWM actually sent          settled 1 = command at goal and both parked
//      sat   bit0 yaw / bit1 tilt PWM saturated this tick
//   K Y|P f0p kvp f0n kvn vmaxp vmaxn ok          characterization result (vmax in deg/s)
//   READY / OK / ERR / WD

#include <Arduino.h>

#include "Pins.h"
#include "Encoder.h"
#include "MotorDriver.h"
#include "LaserSwitch.h"

static const long BAUD = 921600;                  // keep in sync with vision/config.py
static const unsigned long CONTROL_PERIOD_MS = 10;  // 100 Hz
static const unsigned long TELEMETRY_PERIOD_MS = 10;

// ----------------------------------------------------------------------------
// Per-axis state
// ----------------------------------------------------------------------------
struct Axis {
    MotorID motor;
    float cpd;            // counts per degree
    float minDeg, maxDeg;

    // gains
    float kp, kd;
    long tol, exitTol;
    int pwmMin, pwmMax;

    // feedforward: |pwm| = f0 + kv * |v_counts_per_s|, separately per direction
    float f0[2], kv[2];   // [0] = positive direction, [1] = negative

    // state
    long prevCounts;
    float vMeas;          // filtered, counts/s
    float prevErr;
    float boost;          // stiction boost while settling, PWM
    bool parked;
    int pwm;
    bool sat;
};

static Axis ax[2];  // 0 = yaw (12V), 1 = tilt (6V)

// coupled slew limiter state, degrees
static float goalDeg[2] = {0, 0};
static float cmdDeg[2] = {0, 0};
static float cmdVel[2] = {0, 0};   // deg/s
static float goalVel[2] = {0, 0};  // deg/s, sent by the laptop with each goal
static unsigned long goalMs = 0;
static float vmaxDps = 20.0f;
static float accelDps2 = 30.0f;

static const float BOOST_RATE = 1.5f;          // PWM added per stuck 10 ms tick
static const float BOOST_MAX = 60.0f;
static const float FRICTION_BLEND_DPS = 2.0f;  // friction comp fully on above this speed

// Gear backlash compensation (play measured by the laptop during calibration, sent with X).
// The command is in laser-side units. When the command moves -, the motor must sit `play`
// lower than the laser side. On reversal the offset is crossed at its own fast rate
// (the slack has no load), independent of the path's slew limits.
static float play[2] = {0, 0};
static float blOff[2] = {0, 0};     // current offset, 0 (slack on +) .. -play (slack on -)
static float blVel[2] = {0, 0};     // its rate this tick, deg/s (fed forward to the PD)
static int blSide[2] = {1, 1};
static float takeupDps = 40.0f;
static float blExt[2] = {0, 0};     // furthest command reached in the current direction
static const float BL_HYST_DEG = 0.15f;  // command must back off this far to switch side

static bool haveTarget = false;
static unsigned long watchdogMs = 500;
static unsigned long lastCmdMs = 0;

// ----------------------------------------------------------------------------
static long readCounts(const Axis& a) {
    return (a.motor == MOTOR_TWELVE) ? readTwelveCountsAtomic() : readSixCountsAtomic();
}

static float posDeg(const Axis& a) {
    return (float)readCounts(a) / a.cpd;
}

static void initAxis(Axis& a, MotorID m, float cpd, float lo, float hi,
                     float kp, float kd, long tol, long exitTol, int pwmMin, int pwmMax) {
    a.motor = m;
    a.cpd = cpd;
    a.minDeg = lo;
    a.maxDeg = hi;
    a.kp = kp;
    a.kd = kd;
    a.tol = tol;
    a.exitTol = exitTol;
    a.pwmMin = pwmMin;
    a.pwmMax = pwmMax;
    // Until K runs: friction comp only, slightly under the breakaway PWM.
    a.f0[0] = a.f0[1] = 0.8f * pwmMin;
    a.kv[0] = a.kv[1] = 0.0f;
    a.prevCounts = 0;
    a.vMeas = 0;
    a.prevErr = 0;
    a.boost = 0;
    a.parked = true;
    a.pwm = 0;
    a.sat = false;
}

// Start the command at the actual position (after boot / hold / watchdog), so the
// first goal is approached from where the gimbal really is.
static void anchorCommandToActual() {
    for (int i = 0; i < 2; i++) {
        cmdDeg[i] = posDeg(ax[i]);
        cmdVel[i] = 0;
        ax[i].prevCounts = readCounts(ax[i]);
        ax[i].vMeas = 0;
    }
}

static void backlashStep(int i, float dt) {
    // Switch side only after the command really reverses (position hysteresis), so small
    // back-and-forth corrections stay inside the slack instead of swinging across it.
    if (blSide[i] > 0) {
        if (cmdDeg[i] > blExt[i]) blExt[i] = cmdDeg[i];
        else if (cmdDeg[i] < blExt[i] - BL_HYST_DEG) { blSide[i] = -1; blExt[i] = cmdDeg[i]; }
    } else {
        if (cmdDeg[i] < blExt[i]) blExt[i] = cmdDeg[i];
        else if (cmdDeg[i] > blExt[i] + BL_HYST_DEG) { blSide[i] = 1; blExt[i] = cmdDeg[i]; }
    }
    float target = (blSide[i] > 0) ? 0.0f : -play[i];
    float d = target - blOff[i];
    float step = takeupDps * dt;
    if (fabsf(d) <= step) {
        blOff[i] = target;
        blVel[i] = 0;
    } else {
        blOff[i] += (d > 0 ? step : -step);
        blVel[i] = (d > 0 ? takeupDps : -takeupDps);
    }
}

static void holdAll() {
    haveTarget = false;
    for (int i = 0; i < 2; i++) {
        ax[i].parked = true;
        ax[i].pwm = 0;
        cmdVel[i] = 0;
        goalVel[i] = 0;
    }
    stopAllMotors();
}

static void setGoal(float y, float t, float vy, float vt) {
    if (!haveTarget) anchorCommandToActual();
    goalDeg[0] = constrain(y, ax[0].minDeg, ax[0].maxDeg);
    goalDeg[1] = constrain(t, ax[1].minDeg, ax[1].maxDeg);
    goalVel[0] = constrain(vy, -vmaxDps, vmaxDps);
    goalVel[1] = constrain(vt, -vmaxDps, vmaxDps);
    goalMs = millis();
    haveTarget = true;
    lastCmdMs = goalMs;
}

// ----------------------------------------------------------------------------
// Coupled (vector) tracking limiter.
//   desired velocity = goal velocity (sent by the laptop)
//                    + closing velocity toward the goal, capped so it can still brake (sqrt(2aL))
//   then |v| <= vmax and |dv| <= accel*dt on the (yaw, tilt) VECTOR, so both axes stay in sync.
// With the goal's velocity carried forward there is no steady lag on smooth paths; the
// limits only bite on jumps (path switch, click). Between packets the goal is extrapolated
// with its velocity, so the 100 Hz command is continuous instead of a 100 Hz staircase.
// ----------------------------------------------------------------------------
static void slewStep(float dt) {
    float age = fminf((millis() - goalMs) / 1000.0f, 0.05f);   // don't extrapolate stale data far
    float g[2], e[2];
    for (int i = 0; i < 2; i++) {
        g[i] = constrain(goalDeg[i] + goalVel[i] * age, ax[i].minDeg, ax[i].maxDeg);
        e[i] = g[i] - cmdDeg[i];
    }
    float L = sqrtf(e[0] * e[0] + e[1] * e[1]);
    bool goalStill = (goalVel[0] == 0.0f && goalVel[1] == 0.0f);
    float dvMax = accelDps2 * dt;
    float cmdSpeed = sqrtf(cmdVel[0] * cmdVel[0] + cmdVel[1] * cmdVel[1]);

    // Arrived at a stationary goal: land exactly, stop.
    if (goalStill && (L < 1e-4f || (L < 0.01f && cmdSpeed <= 2.0f * dvMax))) {
        cmdDeg[0] = g[0];
        cmdDeg[1] = g[1];
        cmdVel[0] = cmdVel[1] = 0;
        return;
    }

    float vClose = (L > 1e-6f) ? fminf(sqrtf(2.0f * accelDps2 * L), vmaxDps) : 0.0f;
    float vDes[2];
    for (int i = 0; i < 2; i++) {
        vDes[i] = goalVel[i] + ((L > 1e-6f) ? e[i] / L * vClose : 0.0f);
    }
    float sDes = sqrtf(vDes[0] * vDes[0] + vDes[1] * vDes[1]);
    if (sDes > vmaxDps) {
        vDes[0] *= vmaxDps / sDes;
        vDes[1] *= vmaxDps / sDes;
    }
    float dv0 = vDes[0] - cmdVel[0], dv1 = vDes[1] - cmdVel[1];
    float dvn = sqrtf(dv0 * dv0 + dv1 * dv1);
    if (dvn > dvMax) {
        dv0 *= dvMax / dvn;
        dv1 *= dvMax / dvn;
    }
    cmdVel[0] += dv0;
    cmdVel[1] += dv1;

    float s0 = cmdVel[0] * dt, s1 = cmdVel[1] * dt;
    // Never step past a stationary goal.
    if (goalStill && (s0 * e[0] + s1 * e[1]) >= L * L) {
        cmdDeg[0] = g[0];
        cmdDeg[1] = g[1];
        cmdVel[0] = cmdVel[1] = 0;
        return;
    }
    cmdDeg[0] += s0;
    cmdDeg[1] += s1;
}

// ----------------------------------------------------------------------------
// Per-axis control
// ----------------------------------------------------------------------------
static void parkAxis(Axis& a) {
    stopMotor(a.motor);
    a.parked = true;
    a.pwm = 0;
    a.sat = false;
    a.boost = 0;
}

static void controlAxis(Axis& a, float cmdD, float vCmdDps, float dt) {
    long actual = readCounts(a);
    bool moved = (actual != a.prevCounts);
    float vRaw = (float)(actual - a.prevCounts) / dt;
    a.prevCounts = actual;
    a.vMeas = 0.7f * a.vMeas + 0.3f * vRaw;   // light filter; counts are coarse at 100 Hz

    float cmdC = cmdD * a.cpd;
    float vCmd = vCmdDps * a.cpd;               // counts/s
    float err = cmdC - (float)actual;
    bool crossed = (err != 0 && a.prevErr != 0 && ((err > 0) != (a.prevErr > 0)));
    a.prevErr = err;
    bool moving = (vCmdDps != 0.0f);

    if (!moving) {
        if (a.parked && fabsf(err) <= (float)a.exitTol) {
            parkAxis(a);
            return;
        }
        a.parked = false;
        if (fabsf(err) <= (float)a.tol || (crossed && fabsf(err) <= (float)a.exitTol)) {
            parkAxis(a);   // arrived (or just crossed it): stop, don't hunt back
            return;
        }
    } else {
        a.parked = false;
        a.boost = 0;
    }

    float u = a.kp * err + a.kd * (vCmd - a.vMeas);
    if (moving) {
        float blend = fminf(fabsf(vCmdDps) / FRICTION_BLEND_DPS, 1.0f);
        if (vCmd > 0) u += blend * a.f0[0] + a.kv[0] * vCmd;
        else u -= blend * a.f0[1] + a.kv[1] * (-vCmd);
    } else {
        // Settling onto a stopped command: push at least breakaway toward it. If the
        // encoder didn't move this tick, the motor is stuck in stiction: raise the push a
        // little. Once it moves, ease back off so it doesn't lunge.
        if (!moved) a.boost = fminf(a.boost + BOOST_RATE, BOOST_MAX);
        else a.boost = fmaxf(a.boost - BOOST_RATE, 0.0f);
        float floorPwm = (float)a.pwmMin + a.boost;
        if (fabsf(u) < floorPwm) u = (err > 0 ? 1.0f : -1.0f) * floorPwm;
    }

    a.sat = fabsf(u) > (float)a.pwmMax;
    int pwm = constrain((int)lroundf(u), -a.pwmMax, a.pwmMax);
    a.pwm = pwm;
    setMotorPWM(a.motor, pwm);
}

// ----------------------------------------------------------------------------
// Startup characterization: run each axis open-loop at two moderate PWM levels in
// each direction, measure steady speed, fit |pwm| = f0 + kv*|v|. Direction alternates
// every level, so the axis stays near where it started. Aborts past K_MAX_TRAVEL_DEG.
// Result line ends with a reason: ok | travel | nomove | flat, plus the raw speeds
// (deg/s: +low +high -low -high) so a failure can be diagnosed from the log.
// ----------------------------------------------------------------------------
static const float K_MAX_TRAVEL_DEG = 30.0f;  // max excursion from start, either way

static bool runLevel(Axis& a, int pwmSigned, long startCounts, float& vOut) {
    const unsigned long settleMs = 150, measureMs = 150;
    unsigned long t0 = millis();
    long c0 = 0;
    bool measuring = false;
    vOut = 0;
    while (millis() - t0 < settleMs + measureMs) {
        setMotorPWM(a.motor, pwmSigned);  // called repeatedly so the driver ramp completes
        if (!measuring && millis() - t0 >= settleMs) {
            c0 = readCounts(a);
            measuring = true;
        }
        if (fabsf((float)(readCounts(a) - startCounts) / a.cpd) > K_MAX_TRAVEL_DEG) {
            stopMotor(a.motor);
            return false;
        }
        delay(10);
    }
    vOut = (float)(readCounts(a) - c0) / (measureMs / 1000.0f);
    return true;
}

static void characterizeAxis(Axis& a, char name) {
    stopAllMotors();
    delay(200);
    long start = readCounts(a);
    // Test just above friction: that's the speed range tracking actually uses (<= ~20 deg/s),
    // and fast motors stay within the travel limit.
    int p1 = a.pwmMin + 8;
    int p2 = a.pwmMin + 30;
    float v[2][2] = {{0, 0}, {0, 0}};  // [dir][level], counts/s
    const char* reason = "ok";

    // Alternate direction every level (+low, -low, +high, -high) so the axis wobbles
    // around its start instead of running far out and back.
    const int order[4][2] = {{0, 0}, {1, 0}, {0, 1}, {1, 1}};  // {dir, level}
    for (int k = 0; k < 4; k++) {
        int dir = order[k][0], lvl = order[k][1];
        int pw = (lvl == 0 ? p1 : p2) * (dir == 0 ? 1 : -1);
        bool okRun = runLevel(a, pw, start, v[dir][lvl]);
        stopMotor(a.motor);
        delay(250);
        if (!okRun) {
            reason = "travel";
            break;
        }
    }
    // return to the start position open-loop is not needed: the closed loop takes it
    // back to HOME as soon as the laptop sends the next goal.

    float f0[2] = {0, 0}, kv[2] = {0, 0}, vmax[2] = {0, 0};
    if (reason[0] == 'o') {
        for (int dir = 0; dir < 2; dir++) {
            float va = fabsf(v[dir][0]), vb = fabsf(v[dir][1]);
            if (va < 1.0f || vb < 1.0f) {
                reason = "nomove";
                break;
            }
            if (vb <= va + 1.0f) {
                reason = "flat";
                break;
            }
            kv[dir] = (float)(p2 - p1) / (vb - va);
            f0[dir] = constrain((float)p1 - kv[dir] * va, 0.0f, (float)p1);
            vmax[dir] = ((float)a.pwmMax - f0[dir]) / kv[dir] / a.cpd;  // extrapolated top speed
        }
    }

    bool ok = (reason[0] == 'o');
    if (ok) {
        for (int dir = 0; dir < 2; dir++) {
            a.f0[dir] = f0[dir];
            a.kv[dir] = kv[dir];
        }
    }
    Serial.printf("K %c %.2f %.5f %.2f %.5f %.1f %.1f %d %s %.1f %.1f %.1f %.1f\n",
                  name, ok ? f0[0] : a.f0[0], ok ? kv[0] : a.kv[0],
                  ok ? f0[1] : a.f0[1], ok ? kv[1] : a.kv[1], vmax[0], vmax[1], ok ? 1 : 0,
                  reason, v[0][0] / a.cpd, v[0][1] / a.cpd, v[1][0] / a.cpd, v[1][1] / a.cpd);
}

// ----------------------------------------------------------------------------
// Command parsing (non-blocking)
// ----------------------------------------------------------------------------
static char lineBuf[128];
static size_t lineLen = 0;

static Axis* axisFromChar(char c) {
    if (c >= 'a' && c <= 'z') c -= 32;
    if (c == 'Y') return &ax[0];
    if (c == 'P') return &ax[1];
    return nullptr;
}

static void printReady() {
    Serial.printf("READY track v3 wd=%lu vmax=%.1f acc=%.1f\n", watchdogMs, vmaxDps, accelDps2);
}

static void handleLine(char* s) {
    while (*s == ' ' || *s == '\t') s++;
    if (*s == '\0') return;
    char c = s[0];
    if (c >= 'a' && c <= 'z') c -= 32;
    float a = 0, b = 0;

    if (c == 'T') {
        float vy = 0, vt = 0;
        int n = sscanf(s + 1, "%f %f %f %f", &a, &b, &vy, &vt);
        if (n == 2) setGoal(a, b, 0, 0);
        else if (n == 4) setGoal(a, b, vy, vt);
        else Serial.println("ERR T yaw tilt [vyaw vtilt]");
        return;
    }
    if (c == 'H') {
        holdAll();
        Serial.println("OK H");
        return;
    }
    if (c == 'L') {
        int on = 0;
        sscanf(s + 1, "%d", &on);
        setLaser(on != 0);
        Serial.printf("OK L %d\n", on != 0);
        return;
    }
    if (c == 'Z') {
        holdAll();
        writeSixCountsAtomic(0);
        writeTwelveCountsAtomic(0);
        anchorCommandToActual();
        goalDeg[0] = goalDeg[1] = 0;
        Serial.println("OK Z");
        return;
    }
    if (c == 'W') {
        unsigned long ms = 0;
        sscanf(s + 1, "%lu", &ms);
        watchdogMs = ms;
        Serial.printf("OK W %lu\n", watchdogMs);
        return;
    }
    if (c == 'R') {
        if (sscanf(s + 1, "%f %f", &a, &b) == 2 && a > 0 && b > 0) {
            vmaxDps = a;
            accelDps2 = b;
            Serial.printf("OK R %.1f %.1f\n", vmaxDps, accelDps2);
        } else {
            Serial.println("ERR R vmax accel");
        }
        return;
    }
    if (c == 'X') {
        float p0, p1, tk;
        if (sscanf(s + 1, "%f %f %f", &p0, &p1, &tk) == 3) {
            play[0] = constrain(p0, 0.0f, 15.0f);
            play[1] = constrain(p1, 0.0f, 15.0f);
            takeupDps = fmaxf(tk, 1.0f);
            // assume slack on the + side now (laptop calls this after a + approach)
            for (int i = 0; i < 2; i++) {
                blSide[i] = 1;
                blOff[i] = 0;
                blVel[i] = 0;
                blExt[i] = cmdDeg[i];
            }
            Serial.printf("OK X %.2f %.2f %.1f\n", play[0], play[1], takeupDps);
        } else {
            Serial.println("ERR X yawPlay tiltPlay takeupDps");
        }
        return;
    }
    if (c == 'G') {
        char axc = 0;
        float kp, kd;
        long tol, exitTol;
        int pmin, pmax;
        if (sscanf(s + 1, " %c %f %f %ld %ld %d %d", &axc, &kp, &kd, &tol, &exitTol, &pmin, &pmax) != 7) {
            Serial.println("ERR G Y|P kp kd tol exitTol pwmMin pwmMax");
            return;
        }
        Axis* x = axisFromChar(axc);
        if (!x) {
            Serial.println("ERR G axis");
            return;
        }
        x->kp = kp;
        x->kd = kd;
        x->tol = tol;
        x->exitTol = max(tol, exitTol);
        x->pwmMin = pmin;
        x->pwmMax = pmax;
        Serial.println("OK G");
        return;
    }
    if (c == 'F') {
        char axc = 0;
        float f0p, kvp, f0n, kvn;
        if (sscanf(s + 1, " %c %f %f %f %f", &axc, &f0p, &kvp, &f0n, &kvn) != 5) {
            Serial.println("ERR F Y|P f0p kvp f0n kvn");
            return;
        }
        Axis* x = axisFromChar(axc);
        if (!x) {
            Serial.println("ERR F axis");
            return;
        }
        x->f0[0] = f0p;
        x->kv[0] = kvp;
        x->f0[1] = f0n;
        x->kv[1] = kvn;
        Serial.println("OK F");
        return;
    }
    if (c == 'K') {
        holdAll();
        characterizeAxis(ax[0], 'Y');
        characterizeAxis(ax[1], 'P');
        stopAllMotors();
        anchorCommandToActual();
        Serial.println("OK K");
        return;
    }
    if (c == '?') {
        printReady();
        return;
    }
    if (sscanf(s, "%f %f", &a, &b) == 2) {
        setGoal(a, b, 0, 0);
        return;
    }
    Serial.println("ERR unknown");
}

static void pollSerial() {
    while (Serial.available()) {
        char ch = (char)Serial.read();
        if (ch == '\r') continue;
        if (ch == '\n') {
            lineBuf[lineLen] = '\0';
            handleLine(lineBuf);
            lineLen = 0;
        } else if (lineLen < sizeof(lineBuf) - 1) {
            lineBuf[lineLen++] = ch;
        } else {
            lineLen = 0;
        }
    }
}

// ----------------------------------------------------------------------------
void setup() {
    Serial.setRxBufferSize(1024);
    Serial.begin(BAUD);

    initMotors();
    initEncoders();   // boot pose = (0, 0)
    initLaser();

    // kp/kd now only trim errors on top of feedforward. kd acts on velocity ERROR
    // (command - measured), not raw velocity, so it doesn't brake intended motion.
    initAxis(ax[0], MOTOR_TWELVE, COUNTS_PER_DEG_12V, YAW_MIN_DEG, YAW_MAX_DEG,
             3.0f, 0.25f, 3, 6, 38, 180);
    initAxis(ax[1], MOTOR_SIX, COUNTS_PER_DEG_6V, TILT_MIN_DEG, TILT_MAX_DEG,
             2.2f, 0.25f, 4, 8, 45, 180);
    anchorCommandToActual();

    delay(200);
    printReady();
}

void loop() {
    pollSerial();
    unsigned long now = millis();

    if (haveTarget && watchdogMs > 0 && (now - lastCmdMs) > watchdogMs) {
        holdAll();
        Serial.println("WD");
    }

    static unsigned long lastControl = 0;
    unsigned long dtMs = now - lastControl;
    if (dtMs >= CONTROL_PERIOD_MS) {
        lastControl = now;
        float dt = fminf(dtMs / 1000.0f, 0.05f);  // guard against a long stall
        if (haveTarget) {
            slewStep(dt);
            for (int i = 0; i < 2; i++) {
                backlashStep(i, dt);
                controlAxis(ax[i], cmdDeg[i] + blOff[i], cmdVel[i] + blVel[i], dt);
            }
        } else {
            stopAllMotors();
            for (int i = 0; i < 2; i++) {
                ax[i].prevCounts = readCounts(ax[i]);
                ax[i].pwm = 0;
                ax[i].sat = false;
            }
        }
    }

    static unsigned long lastTelem = 0;
    if (now - lastTelem >= TELEMETRY_PERIOD_MS) {
        lastTelem = now;
        bool atGoal = (cmdDeg[0] == goalDeg[0]) && (cmdDeg[1] == goalDeg[1]) &&
                      blVel[0] == 0 && blVel[1] == 0;
        int settled = (!haveTarget || (atGoal && ax[0].parked && ax[1].parked)) ? 1 : 0;
        int sat = (ax[0].sat ? 1 : 0) | (ax[1].sat ? 2 : 0);
        Serial.printf("P %.3f %.3f %.3f %.3f %.3f %.3f %.2f %.2f %d %d %d %d\n",
                      posDeg(ax[0]), posDeg(ax[1]), goalDeg[0], goalDeg[1],
                      cmdDeg[0], cmdDeg[1], cmdVel[0], cmdVel[1],
                      ax[0].pwm, ax[1].pwm, settled, sat);
    }
}
