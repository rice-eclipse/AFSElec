/**
 * roll_control.cpp - Roll hold on the fin tabs (see roll_control.h).
 */
#include "roll_control.h"

#include <math.h>
#include "config.h"

const char* rollControlStatusName(RollControl::Status s)
{
    switch (s) {
        case RollControl::Status::Waiting: return "WAITING";
        case RollControl::Status::Active:  return "ACTIVE";
        case RollControl::Status::Done:    return "DONE";
        case RollControl::Status::Aborted: return "ABORTED";
    }
    return "?";
}

RollControl::Params RollControl::Params::defaults()
{
    Params p;
    p.ratePerDegPerMps = ROLL_FIT_RATE_PER_DEG_PER_MPS;
    p.trimDeg          = ROLL_FIT_TRIM_DEG;
    p.kp               = ROLL_CTRL_KP;
    p.ki               = ROLL_CTRL_KI;
    p.iMaxDeg          = ROLL_CTRL_I_MAX_DEG;
    p.rateMaxDps       = ROLL_CTRL_RATE_MAX_DPS;
    p.cmdSlewDps       = ROLL_CTRL_CMD_SLEW_DPS;
    p.defMaxDeg        = ROLL_CTRL_DEF_MAX_DEG;
    p.speedFloorMps    = ROLL_CTRL_SPEED_FLOOR_MPS;
    p.qbarMinPa        = ROLL_CTRL_QBAR_MIN_PA;
    p.startMs          = ROLL_CTRL_START_MS;
    p.inBoost          = ROLL_CTRL_IN_BOOST;
    p.abortDps         = ROLL_CTRL_ABORT_DPS;
    p.abortErrDeg      = ROLL_CTRL_ABORT_ERR_DEG;
    p.abortHoldMs      = ROLL_CTRL_ABORT_HOLD_MS;
    p.periodUs         = 1'000'000u / ROLL_CTRL_HZ;
    p.bench            = NAV_SERIAL_STATE_CMD && NAV_SERIAL_STATE_MANUAL;
    p.benchSpeedMps    = ROLL_CTRL_BENCH_SPEED_MPS;
    p.program          = ROLL_PROGRAM_ENABLE;
    return p;
}

float RollControl::programTarget(uint32_t msSinceLaunch)
{
    constexpr int n = sizeof(ROLL_PROGRAM_T_MS) / sizeof(ROLL_PROGRAM_T_MS[0]);
    static_assert(n == sizeof(ROLL_PROGRAM_DEG) / sizeof(ROLL_PROGRAM_DEG[0]),
                  "ROLL_PROGRAM_T_MS and ROLL_PROGRAM_DEG must have the same length");
    float target = 0.0f;
    for (int i = 0; i < n; i++)
        if (msSinceLaunch >= ROLL_PROGRAM_T_MS[i]) target = ROLL_PROGRAM_DEG[i];
    return target;
}

static float clampf(float x, float lim) { return x > lim ? lim : (x < -lim ? -lim : x); }

static float wrap180(float a)
{
    a = fmodf(a + 180.0f, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a - 180.0f;
}

float RollControl::center(Status s)
{
    status_ = s;
    deflection_ = 0.0f;
    rateCmd_ = 0.0f;
    return 0.0f;
}

float RollControl::update(uint64_t tUs, FlightState state, float rollRateDps, float speedMps, float qbarPa)
{
    // Roll angle from the gyro, on every sample (0 = the pad orientation)
    float dt = haveLast_ ? (float)(tUs - lastUs_) * 1e-6f : 0.0f;
    if (dt > 0.1f) dt = 0.1f;   // a stall (bench) shouldn't add a huge step
    lastUs_ = tUs;
    haveLast_ = true;

    if (status_ == Status::Done || status_ == Status::Aborted) return 0.0f;

    if (state == FlightState::Launchpad) {   // can't roll on the rail: the reference is set at launch
        roll_ = cmd_ = 0.0f;
        return center(Status::Waiting);
    }
    if (!launched_) {
        launched_ = true;
        launchUs_ = tUs;
        dt = 0.0f;
    }
    if (isfinite(rollRateDps)) roll_ += rollRateDps * dt;

    if (state == FlightState::Descent || state == FlightState::Landed) return center(Status::Done);

    // Abort: roll rate too high, or (while controlling) the roll error too large, for too long. Either
    // means the loop isn't working (e.g. a wrong-sign roll_params.h spinning the rocket up).
    const bool bad = fabsf(rollRateDps) > p_.abortDps || (wasActive_ && fabsf(wrap180(cmd_ - roll_)) > p_.abortErrDeg);
    if (bad) {
        if (!over_) { over_ = true; overSinceUs_ = tUs; }
        else if (tUs - overSinceUs_ >= (uint64_t)p_.abortHoldMs * 1000) return center(Status::Aborted);
    } else {
        over_ = false;
    }

    const uint32_t msSinceLaunch = (uint32_t)((tUs - launchUs_) / 1000);
    const bool phaseOk = p_.inBoost || state == FlightState::Cruising;
    const bool qbarOk = p_.bench || (isfinite(qbarPa) && qbarPa >= p_.qbarMinPa);
    const bool active = phaseOk && msSinceLaunch >= p_.startMs && qbarOk && p_.ratePerDegPerMps != 0.0f;
    if (!active) {
        wasActive_ = false;
        cmd_ = roll_;   // so the command starts from where the rocket is when control (re)starts
        return center(Status::Waiting);
    }

    if (!wasActive_) {   // (re)start: command from the current angle, integral cleared, update now
        wasActive_ = true;
        cmd_ = roll_;
        integ_ = 0.0f;
        lastCtrlUs_ = tUs - p_.periodUs;
    }
    status_ = Status::Active;
    if (tUs - lastCtrlUs_ < p_.periodUs) return deflection_;   // between control updates: hold the tab
    float dtc = (float)(tUs - lastCtrlUs_) * 1e-6f;
    if (dtc > 2e-6f * p_.periodUs) dtc = 2e-6f * p_.periodUs;
    lastCtrlUs_ = tUs;

    // Command: toward the program target (its copy nearest the command: the shortest way), slew-limited.
    // Its rate is fed forward, so a programmed roll is followed rather than chased.
    const float target = p_.program ? programTarget(msSinceLaunch) : 0.0f;
    const float nearest = target + 360.0f * roundf((cmd_ - target) / 360.0f);
    const float step = clampf(nearest - cmd_, p_.cmdSlewDps * dtc);
    cmd_ += step;
    const float cmdRate = step / dtc;

    // Angle error -> wanted roll rate -> tab angle (inverse of the fitted roll response). The integral
    // is kept in tab degrees: a fin-cant-like bias needs the same tab angle at every speed.
    const float e = wrap180(cmd_ - roll_);
    const float v = p_.bench ? p_.benchSpeedMps : (speedMps > p_.speedFloorMps ? speedMps : p_.speedFloorMps);
    const float kv = p_.ratePerDegPerMps * v;   // roll rate per degree of tab, now
    rateCmd_ = clampf(cmdRate + p_.kp * e, p_.rateMaxDps);
    const float dUnclamped = rateCmd_ / kv + p_.trimDeg + integ_;
    const float dI = p_.ki * e * dtc / kv;
    if (fabsf(dUnclamped) <= p_.defMaxDeg || dI * dUnclamped < 0.0f)   // anti-windup: not further into the limit
        integ_ = clampf(integ_ + dI, p_.iMaxDeg);

    deflection_ = clampf(rateCmd_ / kv + p_.trimDeg + integ_, p_.defMaxDeg);
    return deflection_;
}
