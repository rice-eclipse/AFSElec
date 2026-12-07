#include "loop.h"
#include <stdio.h>
#include <math.h>
#include <strings.h>
#include "config.h"
#include "devices.h"
#include "shared.h"
#include "telemetry.h"
#include "boot.h"
#include "NavEKF.h"
#include "leds.h"
#include "flight_state.h"
#include "roll_test.h"
#include "roll_control.h"
#include "pad_indicator.h"
#include "mag_cal.h"
#include "servo.h"

static_assert(!(ROLL_TEST_ENABLE && ROLL_CTRL_ENABLE), "ROLL_TEST_ENABLE and ROLL_CTRL_ENABLE both drive the fin tabs: turn one off");
static_assert(!ROLL_CTRL_ENABLE || ROLL_FIT_MEASURED || ROLL_CTRL_ALLOW_PRIOR,
              "ROLL_CTRL_ENABLE needs a measured roll_params.h (fly the roll test, then run afs_fit_roll_test.m). "
              "The prior doesn't know which way the tabs roll the rocket. Bench only: ROLL_CTRL_ALLOW_PRIOR");
#include "serial_in.h"

// ============================================================================
// Sensor task (core 0): poll everything as fast as possible
// ============================================================================
static Sample emptySample()
{
    Sample s{};
    s.imuAx = s.imuAy = s.imuAz = s.imuGx = s.imuGy = s.imuGz = s.imuTemp = NAN;
    s.kxX = s.kxY = s.kxZ = NAN;
    s.magX = s.magY = s.magZ = NAN;
    s.pressure = s.baroTemp = s.altitude = NAN;
    s.tmp117 = NAN;
    s.busV = s.currentMa = s.powerMw = NAN;
    return s;
}

// TMP117 / INA219 on core 1 (navigation logger, and the speed test with navigation), each at its own rate
struct AuxReadings { float boardTemp = NAN, busV = NAN, currentMa = NAN, powerMw = NAN; };
struct AuxPoller {
    uint64_t nextTempUs = 0, nextPowerUs = 0;
    /** Returns FRESH_TMP / FRESH_INA for what was read. */
    uint8_t poll(AuxReadings& a);
};

// Each poll function reads the sensor only if it has a new sample, updates `s`, and returns its FRESH_ bit (or 0)

static uint8_t pollImu(Sample& s)
{
    ICM45686::Data d;
    if (!imu.dataReady() || !imu.read(d)) return 0;
    s.imuAx = d.ax; s.imuAy = d.ay; s.imuAz = d.az;
    s.imuGx = d.gx; s.imuGy = d.gy; s.imuGz = d.gz; s.imuTemp = d.temperature;
    g_stats.imuNew++;
    return FRESH_IMU;
}

static uint8_t pollAccel(Sample& s)
{
    if (!acc.dataReady()) return 0;
    KX134::Data d;
    bool ok = acc.read(d);
    acc.clearInterrupts();   // release the data-ready flag so the next one is a new sample
    if (!ok) return 0;
    s.kxX = d.x; s.kxY = d.y; s.kxZ = d.z;
    g_stats.accNew++;
    return FRESH_KX134;
}

static uint8_t pollMag(Sample& s)
{
    MMC5983MA::Data d;
    if (!mag.dataReady() || !mag.read(d)) return 0;   // reading the data clears Meas_M_Done
    s.magX = d.x; s.magY = d.y; s.magZ = d.z;
    g_stats.magNew++;
    return FRESH_MAG;
}

static uint8_t pollBaro(Sample& s)
{
    if (!baro.update(BARO_TEMP_EVERY)) return 0;   // non-blocking state machine
    s.pressure = baro.getPressure();
    s.baroTemp = baro.getTemperature();
    s.altitude = baro.getAltitude();
    g_stats.baroNew++;
    return FRESH_BARO;
}

static uint8_t pollPower(Sample& s)
{
    if (!pwr.conversionReady()) return 0;
    s.busV = pwr.readBusVoltage();
    s.currentMa = pwr.readCurrent_mA();
    s.powerMw = pwr.readPower_mW();   // reading power clears the ready flag
    g_stats.inaNew++;
    return FRESH_INA;
}

static uint8_t pollTemp(Sample& s)
{
    if (!temp.dataReady()) return 0;
    s.tmp117 = temp.readTemperature();
    g_stats.tmpNew++;
    return FRESH_TMP;
}

/** Sends a snapshot to the logger without ever blocking; counts it as dropped if the queue is full. */
static void publish(Sample& s, uint8_t fresh, uint64_t tUs)
{
    s.tUs = tUs;
    s.seq = g_stats.produced++;
    s.fresh = fresh;
    if (!g_samples.send(s, 0)) g_stats.dropped++;
    uint32_t queued = g_samples.count();
    if (queued > g_stats.maxQueued) g_stats.maxQueued = queued;
}

// ----------------------------------------------------------------------------
// Speed test with navigation (RUN_SPEED_TEST_NAV): the nav task's calculations on every snapshot,
// with its own filter / state machine / roll controller (the real ones start fresh afterwards).
// Nothing is moved: the roll control output is computed and thrown away.
// ----------------------------------------------------------------------------
static RollControl::Params speedNavRollParams()
{
    RollControl::Params p = RollControl::Params::defaults();
    p.bench = true;                       // fixed speed, no dynamic pressure check
    p.startMs = 0;
    p.abortDps = p.abortErrDeg = 1e9f;    // never stops, so the control law runs for the whole test
    return p;
}

struct SpeedNav {
    NavEKF ekf;
    FlightStateMachine flight;
    RollControl roll{speedNavRollParams()};
    bool rollLaunched = false;
    NavEKF::Config cfg;
    bool started = false;
    uint64_t avgStartUs = 0;
    ekf::Vec3 accSum = ekf::Vec3::zeros(), magSum = ekf::Vec3::zeros();
    double pSum = 0.0, tSum = 0.0;
    uint32_t accN = 0, magN = 0, pN = 0;
    float pressure = NAN, padPressure = 1013.25f, padTempK = 288.15f;
    ekf::Vec3 stillGyroRef = ekf::Vec3::zeros(), stillAccRef = ekf::Vec3::zeros();
    bool stillInit = false;
    uint64_t lastImuUs = 0;
    float maxGyroDps = 0.0f, maxAccelDevG = 0.0f;   // raw motion (computed every sample, as in flight)
    ekf::Vec3 rateSum = ekf::Vec3::zeros(), accAvgSum = ekf::Vec3::zeros();
    uint32_t avgN = 0;
    uint64_t nextRow = 0;
    NavRow row{};
};
static SpeedNav speedNav;   // ~3 kB: static, not on the task stack

static void speedNavEkf(uint32_t t0)
{
    const uint32_t us = time_us_32() - t0;
    g_stats.ekfUs += us;
    if (us > g_stats.ekfMaxUs) g_stats.ekfMaxUs = us;
}

/** One snapshot through the navigation calculations (mirrors navFeed() and the nav task's loop). */
static void speedNavStep(const Sample& s, uint8_t fresh, uint64_t now)
{
    SpeedNav& n = speedNav;
    RunStats& st = g_stats;
    const bool imuNew = fresh & FRESH_IMU, magNew = fresh & FRESH_MAG, baroNew = fresh & FRESH_BARO;

    // Sensor values in the filter's (IMU) axes and units, as navReadImu() / navReadMag() give them
    ekf::Vec3 a = ekf::Vec3::zeros(), g = ekf::Vec3::zeros(), m = ekf::Vec3::zeros();
    if (imuNew) {
        a = ekf::vec3(s.imuAx, s.imuAy, s.imuAz) * NavEKF::G;
        g = ekf::vec3(s.imuGx, s.imuGy, s.imuGz) * NavEKF::DEG2RAD;
    }
    if (magNew) {
        const float raw[3] = {s.magX, s.magY, s.magZ};
        for (int i = 0; i < 3; i++) m[i] = MAG_SIGN[i] * raw[MAG_AXIS[i]];
    }
    if (baroNew) n.pressure = s.pressure;

    // ---- Start-up: average NAV_ALIGN_AVG_MS, then start the filter (like the nav task) ----
    if (!n.started) {
        if (n.avgStartUs == 0) n.avgStartUs = now;
        if (imuNew) { n.accSum = n.accSum + a; n.accN++; }
        if (magNew) { n.magSum = n.magSum + m; n.magN++; }
        if (baroNew) { n.pSum += s.pressure; n.tSum += s.baroTemp; n.pN++; }
        if (now - n.avgStartUs < (uint64_t)NAV_ALIGN_AVG_MS * 1000 || n.accN == 0) return;
        n.cfg.padTemperatureK = n.pN ? 273.15f + (float)(n.tSum / n.pN) : 288.15f;
        n.cfg.magDeclinationDeg = MAG_DECLINATION_DEG;
        for (int i = 0; i < 3; i++) {
            n.cfg.rocketAxis[i] = ROCKET_AXIS[i];
            n.cfg.rocketRollRefAxis[i] = ROCKET_ROLL_REF_AXIS[i];
        }
        n.cfg.magFlightHeadingOnly = MAG_FLIGHT_HEADING_ONLY;
        n.padTempK = n.cfg.padTemperatureK;
        n.padPressure = n.pN ? (float)(n.pSum / n.pN) : 1013.25f;
        const ekf::Vec3 magAvg = n.magN ? n.magSum * (1.0f / n.magN) : ekf::Vec3::zeros();
        const uint32_t t0 = time_us_32();
        n.started = n.ekf.begin(n.padPressure, n.accSum * (1.0f / n.accN), magAvg, now, n.cfg);
        speedNavEkf(t0);
        st.navStarted = n.started;
        if (n.started) n.ekf.setInFlight(true);   // flight mode: flight process noise, flight magnetometer path
        if (!n.started) {   // try again with a new average
            n.avgStartUs = now;
            n.accSum = n.magSum = ekf::Vec3::zeros();
            n.pSum = n.tSum = 0.0;
            n.accN = n.magN = n.pN = 0;
        }
        n.nextRow = now;
        return;
    }

    // ---- Feed the filter ----
    if (imuNew) {
        // High-g blend (the pad offset isn't measured here: zero)
        if (HIGHG_ENABLE && g_status.acc && isfinite(s.kxX)) {
            const float raw[3] = {s.kxX, s.kxY, s.kxZ};
            ekf::Vec3 h;
            for (int i = 0; i < 3; i++) h[i] = HIGHG_SIGN[i] * raw[HIGHG_AXIS[i]] * NavEKF::G;
            const float hg = ekf::norm(h) / NavEKF::G;
            float w = (hg - HIGHG_RETURN_G) / (HIGHG_SWITCH_G - HIGHG_RETURN_G);
            w = w < 0.0f ? 0.0f : (w > 1.0f ? 1.0f : w);
            if (w > 0.0f) a = a * (1.0f - w) + h * w;
        }
        const uint32_t t0 = time_us_32();
        n.ekf.imu(now, a, g);
        speedNavEkf(t0);
        st.ekfImu++;
    }
    if (magNew) {
        const uint32_t t0 = time_us_32();
        const ekf::UpdateResult r = n.ekf.magnetometer(now, m);
        speedNavEkf(t0);
        if (r.status != ekf::UpdateStatus::Skipped) st.ekfMag++;   // fused (or tried), not rate-limited
    }
    const float mach = machNumber(n.ekf.speed(), n.ekf.altitude(), n.padTempK);
    const bool baroLocked = mach >= BARO_LOCKOUT_MACH_MIN && mach <= BARO_LOCKOUT_MACH_MAX;
    if (baroNew && !baroLocked) {
        const uint32_t t0 = time_us_32();
        const ekf::UpdateResult r = n.ekf.baroPressure(now, s.pressure);
        speedNavEkf(t0);
        if (r.status != ekf::UpdateStatus::Skipped) st.ekfBaro++;
    }
    const float tK = n.padTempK - 0.0065f * (n.ekf.altitude() > 0.0f ? n.ekf.altitude() : 0.0f);
    const float rho = isfinite(n.pressure) ? n.pressure * 100.0f / (287.05f * tK) : NAN;
    const float qbar = 0.5f * rho * n.ekf.speed() * n.ekf.speed();

    // ---- Per IMU sample: stillness, flight state machine, roll control ----
    if (imuNew) {
        const ekf::Vec3 ac = a - n.ekf.accelBias();
        const ekf::Vec3 w = g - n.ekf.gyroBias();
        FlightInputs in;
        in.accelG = ekf::norm(ac) / NavEKF::G;
        in.axialG = (ac[0] * ROCKET_AXIS[0] + ac[1] * ROCKET_AXIS[1] + ac[2] * ROCKET_AXIS[2]) / NavEKF::G;
        in.gyroDps = ekf::norm(w) * NavEKF::RAD2DEG;
        in.altM = n.ekf.altitude();
        in.vertSpeed = n.ekf.verticalSpeed();
        if (!n.stillInit) {
            n.stillGyroRef = g;
            n.stillAccRef = a;
            n.stillInit = true;
        } else {
            const float motionDps = ekf::norm(g - n.stillGyroRef) * NavEKF::RAD2DEG;
            const float motionG = ekf::norm(a - n.stillAccRef) / NavEKF::G;
            if (motionDps > n.maxGyroDps) n.maxGyroDps = motionDps;
            if (motionG > n.maxAccelDevG) n.maxAccelDevG = motionG;
            float k = (float)(now - n.lastImuUs) * 1e-6f / STILL_REF_TAU_S;
            k = k > 1.0f ? 1.0f : k;
            n.stillGyroRef = n.stillGyroRef + (g - n.stillGyroRef) * k;
            n.stillAccRef = n.stillAccRef + (a - n.stillAccRef) * k;
        }
        n.lastImuUs = now;
        const float rollRateDps = (w[0] * ROCKET_AXIS[0] + w[1] * ROCKET_AXIS[1] + w[2] * ROCKET_AXIS[2]) * NavEKF::RAD2DEG;
        n.rateSum = n.rateSum + w;
        n.accAvgSum = n.accAvgSum + ac;
        n.avgN++;
        n.flight.update(now, in);   // the detectors run (it stays LAUNCHPAD on the bench)
        // Roll control as if coasting (once on the pad first, so it sets its reference)
        n.roll.update(now, n.rollLaunched ? FlightState::Cruising : FlightState::Launchpad, rollRateDps,
                      n.ekf.speed(), qbar);
        n.rollLaunched = true;
    }
    // In flight (boost / coast) there is no pad hold or leveling (those run at NAV_STATIONARY_HZ only
    // on the ground and after apogee): everything above runs on every sample, as here.
    n.ekf.setFreezeBiases(FREEZE_BIASES_IN_FLIGHT);

    // ---- Nav row values at the in-flight log rate (computed like navPublish(), not logged) ----
    if (now >= n.nextRow) {
        n.nextRow += 1'000'000 / NAV_LOG_FLIGHT_HZ;
        if (n.nextRow < now) n.nextRow = now + 1'000'000 / NAV_LOG_FLIGHT_HZ;
        NavRow& r = n.row;
        const float inv = n.avgN ? 1.0f / n.avgN : 0.0f;
        r.p = n.rateSum[0] * inv * NavEKF::RAD2DEG;
        r.q = n.rateSum[1] * inv * NavEKF::RAD2DEG;
        r.r = n.rateSum[2] * inv * NavEKF::RAD2DEG;
        r.ax = n.accAvgSum[0] * inv; r.ay = n.accAvgSum[1] * inv; r.az = n.accAvgSum[2] * inv;
        n.rateSum = n.accAvgSum = ekf::Vec3::zeros();
        n.avgN = 0;
        r.mach = mach;
        r.speed = n.ekf.speed();
        r.qbar = qbar;
        r.tabDeg = n.roll.deflection();
        r.rollAngle = n.roll.rollDeg();
        r.rollCmd = n.roll.rollCmdDeg();
        const ekf::Quat& q = n.ekf.quaternion();
        r.qw = q.w; r.qx = q.x; r.qy = q.y; r.qz = q.z;
        const NavEKF::RocketAngles ang = n.ekf.rocketAngles();
        r.roll = ang.roll; r.pitch = ang.pitch; r.yaw = ang.yaw;
        r.tilt = n.ekf.tilt(); r.tiltAz = n.ekf.tiltAzimuth();
        r.north = n.ekf.north(); r.east = n.ekf.east(); r.alt = n.ekf.altitude();
        const ekf::Vec3& v = n.ekf.velocityNED();
        r.vn = v[0]; r.ve = v[1]; r.vd = v[2];
        r.baroAlt = isfinite(n.pressure) ? n.ekf.altitudeAt(n.pressure) : NAN;
        r.tiltStd = n.ekf.tiltStd(); r.headingStd = n.ekf.headingStd();
        r.altStd = n.ekf.altitudeStd(); r.horizStd = n.ekf.horizontalStd();
        st.navRows++;
        st.lastRoll = r.roll; st.lastPitch = r.pitch; st.lastYaw = r.yaw; st.lastAlt = r.alt; st.lastTilt = r.tilt;
    }
}

/** arg: nullptr = sensors and logging only; non-null = also the navigation calculations (speedNavStep). */
void sensorTask(void* arg)
{
    const SensorStatus& on = g_status;
    const bool withNav = arg != nullptr;
    g_stats.nav = withNav;   // (speedNav starts fresh: this runs once per boot)
    Sample s = emptySample();

    const uint64_t start = time_us_64();
    const uint64_t stop = start + (uint64_t)RECORD_DURATION_MS * 1000;
    uint64_t nextIna = start, nextTmp = start;
    uint64_t now = start;
    const uint64_t pubPeriod = 1'000'000ull / NAV_LOG_FLIGHT_HZ;   // with navigation only
    uint64_t nextPub = start;
    uint8_t pending = 0;

    while (now < stop) {
        uint8_t fresh = 0;

        // Fast SPI sensors: checked every loop
        if (on.imu)  fresh |= pollImu(s);
        if (on.acc)  fresh |= pollAccel(s);
        if (on.mag)  fresh |= pollMag(s);
        if (on.baro) fresh |= pollBaro(s);

        // Slow I2C sensors: checked every INA219_POLL_US / TMP117_POLL_US. Not with navigation: in
        // flight the logger (core 1) reads them, never the nav loop (~300 us per INA219 read)
        now = time_us_64();
        if (!withNav && on.pwr && now >= nextIna) {
            nextIna = now + INA219_POLL_US;
            fresh |= pollPower(s);
        }
        if (!withNav && on.temp && now >= nextTmp) {
            nextTmp = now + TMP117_POLL_US;
            fresh |= pollTemp(s);
        }

        g_stats.loops++;
        if (!withNav) {
            if (fresh) publish(s, fresh, now - start);
        } else {
            // With navigation: one row to the SD card at the in-flight nav log rate, like the real
            // nav log (the FRESH_ bits say what was new since the previous row)
            pending |= fresh;
            if (pending && now >= nextPub) {
                nextPub += pubPeriod;
                if (nextPub < now) nextPub = now + pubPeriod;
                publish(s, pending, now - start);
                pending = 0;
            }
        }
        if (withNav && fresh) {   // after publishing, so the snapshot reaches the logger first
            const uint32_t t0 = time_us_32();
            speedNavStep(s, fresh, time_us_64());
            const uint32_t us = time_us_32() - t0;
            g_stats.navUs += us;
            if (us > g_stats.navMaxUs) g_stats.navMaxUs = us;
        }
        now = time_us_64();
    }

    g_stats.sensorUs = now - start;
    g_sensorsDone = true;
    g_events.set(EVT_SENSOR_DONE);
    vTaskDelete(nullptr);
}

// ============================================================================
// Logger task (core 1): write snapshots to the SD card as fast as possible
// ============================================================================
static void writeCsvRow(const Sample& s)
{
    logFile.add(s.tUs).add(s.seq).add((uint32_t)s.fresh)
           .add(s.imuAx, 4).add(s.imuAy, 4).add(s.imuAz, 4).add(s.imuGx, 2).add(s.imuGy, 2).add(s.imuGz, 2)
           .add(s.imuTemp, 2)
           .add(s.kxX, 3).add(s.kxY, 3).add(s.kxZ, 3)
           .add(s.magX, 5).add(s.magY, 5).add(s.magZ, 5)
           .add(s.pressure, 2).add(s.baroTemp, 2).add(s.altitude, 2)
           .add(s.tmp117, 3)
           .add(s.busV, 3).add(s.currentMa, 1).add(s.powerMw, 1)
           .endRow();
}

/** Reads the TMP117 / INA219 when due (NAV_TEMP_HZ / NAV_POWER_HZ) and they have new data. */
uint8_t AuxPoller::poll(AuxReadings& a)
{
    const SensorStatus& on = g_status;
    const uint64_t now = time_us_64();
    uint8_t fresh = 0;
    if (on.temp && now >= nextTempUs) {
        nextTempUs = now + 1'000'000ull / NAV_TEMP_HZ;
        if (temp.dataReady()) {
            a.boardTemp = temp.readTemperature();
            fresh |= FRESH_TMP;
        }
    }
    if (on.pwr && now >= nextPowerUs) {
        nextPowerUs = now + 1'000'000ull / NAV_POWER_HZ;
        if (pwr.conversionReady()) {
            a.busV = pwr.readBusVoltage();
            a.currentMa = pwr.readCurrent_mA();
            a.powerMw = pwr.readPower_mW();   // reading power clears the ready flag
            fresh |= FRESH_INA;
        }
    }
    return fresh;
}

/** arg: nullptr = plain speed test; non-null = with navigation (the I2C sensors are read here, as in flight). */
void loggerTask(void* arg)
{
    const bool withNav = arg != nullptr;
    const bool toFile = g_stats.fileOk;
    const uint64_t start = time_us_64();
    // With navigation the TMP117 and INA219 are read on this core like pollAux() in flight, and
    // their latest values go into every row
    AuxPoller aux;
    AuxReadings auxVal;

    Sample s;
    while (true) {
        if (withNav) {
            const uint8_t f = aux.poll(auxVal);
            if (f & FRESH_TMP) g_stats.tmpNew++;
            if (f & FRESH_INA) g_stats.inaNew++;
        }
        if (g_samples.receive(s, withNav ? 1 : 5)) {
            if (withNav) {
                s.tmp117 = auxVal.boardTemp;
                s.busV = auxVal.busV; s.currentMa = auxVal.currentMa; s.powerMw = auxVal.powerMw;
            }
            if (toFile) writeCsvRow(s);
            g_stats.logged++;
        } else if (g_sensorsDone && g_samples.empty()) {
            break;   // sensor loop finished and everything it produced has been written
        }
    }

    if (toFile) {
        g_stats.writeErrors = logFile.errorCount();
        if (!logFile.close()) g_stats.writeErrors++;
    }
    g_stats.loggerUs = time_us_64() - start;
    g_events.set(EVT_LOGGER_DONE);
    vTaskDelete(nullptr);
}

// ============================================================================
// End-of-run report
// ============================================================================
static double hzOf(uint32_t count, uint64_t us) { return us ? count * 1e6 / (double)us : 0.0; }

/** One rate line; with `first`, the same rate from the first run (without navigation) next to it. */
static void printRate(const char* name, uint32_t count, uint64_t us, const char* note, const RunStats* first = nullptr,
                      uint32_t firstCount = 0, uint64_t firstUs = 0)
{
    const double hz = hzOf(count, us);
    if (first) {
        const double hz1 = hzOf(firstCount, firstUs);
        printf("  %-26s %9.1f Hz  (%lu)   without nav %9.1f Hz  %+6.1f%%%s\n", name, hz, (unsigned long)count, hz1,
               hz1 > 0 ? 100.0 * (hz - hz1) / hz1 : 0.0, note);
    } else {
        printf("  %-26s %9.1f Hz  (%lu)%s\n", name, hz, (unsigned long)count, note);
    }
}

void printRunReport(const RunStats* first)
{
    const RunStats& r = g_stats;
    const SensorStatus& on = g_status;
    const uint64_t us = r.sensorUs;
    const RunStats* f = (r.nav && first && first->sensorUs) ? first : nullptr;   // comparison
    const uint64_t fu = f ? f->sensorUs : 0;
#define CMP(field) f, f ? f->field : 0, fu

    if (r.fileOk) {
        printf("Ending write: %s, %lu rows%s\n", g_logName, (unsigned long)r.logged,
               r.writeErrors ? " (SD write errors, file may be incomplete)" : "");
    }

    printf("\n========== Max-rate test%s (%.1f s) ==========\n", r.nav ? " WITH NAVIGATION" : "", us / 1e6);
    printf("Sensor task (core 0), new samples per second:\n");
    printRate("loop (all sensors polled)", r.loops, us, "", CMP(loops));
    printRate("ICM45686 accel+gyro", r.imuNew, us, on.imu ? "  [ODR 6400 Hz]" : "  [not started]", CMP(imuNew));
    printRate("KX134 accel", r.accNew, us, on.acc ? "  [ODR 25600 Hz]" : "  [not started]", CMP(accNew));
    printRate("MMC5983MA mag", r.magNew, us, on.mag ? "  [1000 Hz continuous]" : "  [not started]", CMP(magNew));
    printRate("MS5611 pressure", r.baroNew, us, on.baro ? "  [OSR 256]" : "  [not started]", CMP(baroNew));
    printRate("TMP117 temperature", r.tmpNew, us,
              !on.temp ? "  [not started]" : r.nav ? "  [core 1, NAV_TEMP_HZ, as in flight]" : "  [15.5 ms conversion]",
              CMP(tmpNew));
    printRate("INA219 power", r.inaNew, us,
              !on.pwr ? "  [not started]" : r.nav ? "  [core 1, NAV_POWER_HZ, as in flight]" : "  [12-bit shunt + bus]",
              CMP(inaNew));
    printRate("snapshots produced", r.produced, us, r.nav ? "  [NAV_LOG_FLIGHT_HZ, as in flight]" : "", CMP(produced));

    printf("Logger task (core 1):\n");
    printRate(r.fileOk ? "rows written to SD" : "snapshots consumed (no SD)", r.logged, r.loggerUs, "", f,
              f ? f->logged : 0, f ? f->loggerUs : 0);
    printf("  dropped (logger behind):   %lu of %lu (%.1f%%), max queue fill %lu / %lu\n",
           (unsigned long)r.dropped, (unsigned long)r.produced,
           r.produced ? 100.0 * r.dropped / r.produced : 0.0, (unsigned long)r.maxQueued,
           (unsigned long)SAMPLE_QUEUE_LEN);
#undef CMP

    if (r.nav) {
        printf("Navigation calculations (core 0, same loop; nothing moved):\n");
        if (!r.navStarted) {
            printf("  the EKF did not start (no IMU data?)\n");
        } else {
            printf("  load:                      %5.1f%% of core 0 (EKF alone %.1f%%)\n",
                   us ? 100.0 * r.navUs / (double)us : 0.0, us ? 100.0 * r.ekfUs / (double)us : 0.0);
            printf("  longest for one snapshot:  %lu us (longest EKF call %lu us)\n", (unsigned long)r.navMaxUs,
                   (unsigned long)r.ekfMaxUs);
            printRate("EKF IMU updates", r.ekfImu, us, "");
            printRate("EKF magnetometer fusions", r.ekfMag, us, "  [max 1/magFusePeriodS]");
            printRate("EKF barometer fusions", r.ekfBaro, us, "  [max 1/baroFusePeriodS]");
            printRate("nav rows computed", r.navRows, us, "  [NAV_LOG_FLIGHT_HZ; not logged]");
            printf("  final estimate:            roll %.1f pitch %.1f yaw %.1f deg, tilt %.1f deg, alt %.2f m\n",
                   r.lastRoll, r.lastPitch, r.lastYaw, r.lastTilt, r.lastAlt);
        }
    }
    printf("============================================\n");
}

// ============================================================================
// Navigation: NavEKF at full sensor speed (core 0), forever
// ============================================================================
static NavEKF nav;                 // ~2.5 kB: static, not on the task stack
static float  navLastPressure = NAN;
static FlightStateMachine flight;
static float  navPadTempK = 288.15f;
static float  navMach = 0.0f;
static bool   navBaroLocked = false;   // transonic: barometer not fed to the EKF
static bool   navImuNew = false;       // navFeed() got a new IMU sample
static ekf::Vec3 navAccel = ekf::Vec3::zeros(), navGyro = ekf::Vec3::zeros();   // latest IMU sample fed to the EKF
static bool   navMagNew = false;       // navFeed() got a new magnetometer sample
static ekf::Vec3 navMag = ekf::vec3(NAN, NAN, NAN);   // latest magnetometer reading fed to the EKF (IMU axes, gauss)
// High-g blend: the KX134 takes over from the ICM45686 accelerometer between HIGHG_RETURN_G and HIGHG_SWITCH_G
static bool   navHighGOk = false;                          // KX134 passed the pad cross-check
static bool   navUsingHighG = false;                       // the KX134 is more than half of the accelerometer now
static float  navHighGMag = 0.0f;                          // latest KX134 |accel|, g
static ekf::Vec3 navHighGOffset = ekf::Vec3::zeros();      // KX134 -> ICM45686 offset from the pad, m/s^2
// Roll test / roll control, and the rate/accel averages logged with every row
static RollTest  rollTest;
static RollControl rollCtrl;
static ekf::Vec3 navRateSum = ekf::Vec3::zeros(), navAccSum = ekf::Vec3::zeros();   // bias-corrected, since the last row
static float     navRollRateSum = 0.0f;
static uint32_t  navAvgN = 0;
// "state" serial command: the logger (core 1) counts requests, the nav task (core 0) applies them
static volatile uint32_t navStateRequests = 0;
static float  navImuTemp = NAN, navBaroTemp = NAN;   // latest die temperatures, deg C
static bool   navFileOk = false;
static char   navLogName[48];

// Sensor reads in the filter's (IMU) axes and units; each returns true only for a new sample
static bool navReadImu(ekf::Vec3& accel, ekf::Vec3& gyro)
{
    ICM45686::Data d;
    if (!imu.dataReady() || !imu.read(d)) return false;
    accel = ekf::vec3(d.ax, d.ay, d.az) * NavEKF::G;          // g -> m/s^2
    gyro = ekf::vec3(d.gx, d.gy, d.gz) * NavEKF::DEG2RAD;     // deg/s -> rad/s
    navImuTemp = d.temperature;
    return true;
}

/** Latest KX134 reading in IMU axes, m/s^2, without the pad offset (no data-ready wait: newest sample). */
static bool navReadHighG(ekf::Vec3& accel)
{
    KX134::Data d;
    if (!acc.read(d)) return false;
    const float m[3] = {d.x, d.y, d.z};
    for (int i = 0; i < 3; i++) accel[i] = HIGHG_SIGN[i] * m[HIGHG_AXIS[i]] * NavEKF::G;   // KX134 -> IMU axes
    return true;
}

static bool navReadMag(ekf::Vec3& field)
{
    MMC5983MA::Data d;
    if (!mag.dataReady() || !mag.read(d)) return false;
    const float m[3] = {d.x, d.y, d.z};
    for (int i = 0; i < 3; i++) field[i] = MAG_SIGN[i] * m[MAG_AXIS[i]];   // magnetometer -> IMU axes
    return true;
}

static bool navReadBaro(float& mbar)
{
    if (!baro.update(BARO_TEMP_EVERY)) return false;
    mbar = baro.getPressure();
    navBaroTemp = baro.getTemperature();
    return true;
}

/** Time spent inside the EKF, accumulated between log rows. */
struct EkfTimer {
    uint32_t busyUs = 0, maxUs = 0;
    void add(uint32_t t0) {
        const uint32_t us = time_us_32() - t0;
        busyUs += us;
        if (us > maxUs) maxUs = us;
    }
};

struct NavCounts { uint32_t imu = 0, baro = 0, mag = 0, rows = 0, dropped = 0; };

/** Feeds every sensor that has new data to the filter. */
static void navFeed(EkfTimer& timer, NavCounts& n)
{
    const SensorStatus& on = g_status;
    ekf::Vec3 a, g, m;
    float p;
    navImuNew = false;
    navMagNew = false;
    if (on.imu && navReadImu(a, g)) {
        // High-g blend: the ICM45686 accelerometer (+-16 g) nears clipping at high g, so the KX134
        // takes over gradually: ICM45686 alone below HIGHG_RETURN_G, KX134 alone above HIGHG_SWITCH_G,
        // mixed linearly in between (no step when the source changes). The gyro is always the ICM45686.
        ekf::Vec3 h;
        if (navHighGOk && navReadHighG(h)) {
            h = h + navHighGOffset;
            navHighGMag = ekf::norm(h) / NavEKF::G;
            float w = (navHighGMag - HIGHG_RETURN_G) / (HIGHG_SWITCH_G - HIGHG_RETURN_G);
            w = w < 0.0f ? 0.0f : (w > 1.0f ? 1.0f : w);
            navUsingHighG = w >= 0.5f;   // logged high_g: mostly the KX134
            if (w > 0.0f) a = a * (1.0f - w) + h * w;
        } else {
            navUsingHighG = false;
        }
        const uint32_t t0 = time_us_32();
        nav.imu(time_us_64(), a, g);
        timer.add(t0);
        n.imu++;
        navAccel = a;
        navGyro = g;
        navImuNew = true;
    }
    if (on.mag && navReadMag(m)) {
        const uint32_t t0 = time_us_32();
        nav.magnetometer(time_us_64(), m);
        timer.add(t0);
        n.mag++;
        navMag = m;
        navMagNew = true;
    }
    if (on.baro && navReadBaro(p)) {
        navLastPressure = p;   // still logged (baro_alt_m) while locked out, for comparison
        if (!navBaroLocked) {
            const uint32_t t0 = time_us_32();
            nav.baroPressure(time_us_64(), p);
            timer.add(t0);
            n.baro++;
        }
    }
}

/**
 * Hands a snapshot of the navigation calibration to the logger, which appends it to NAV_CAL_FILE.
 * accAvg / magAvg: raw accelerometer and magnetometer averages over the recent still period.
 */
static void navSendCal(uint8_t kind, uint64_t tUs, const ekf::Vec3& accAvg, const ekf::Vec3& magAvg, uint32_t stillMs)
{
    if (!g_navCal) return;
    NavCalRecord c{};
    c.kind = kind;
    c.tUs = tUs;
    const ekf::Vec3& bg = nav.gyroBias();
    const ekf::Vec3& ba = nav.accelBias();
    for (int i = 0; i < 3; i++) {
        c.gyroBiasDps[i] = bg[i] * NavEKF::RAD2DEG;
        c.accelBias[i] = ba[i];
        c.accelAvg[i] = accAvg[i];
        c.magAvg[i] = magAvg[i];
        c.highGOffset[i] = navHighGOffset[i];
    }
    const NavEKF::RocketAngles ang = nav.rocketAngles();
    c.roll = ang.roll; c.pitch = ang.pitch; c.yaw = ang.yaw;
    c.tilt = nav.tilt(); c.tiltAz = nav.tiltAzimuth();
    c.tiltStd = nav.tiltStd(); c.headingStd = nav.headingStd();
    c.padPressure = nav.padPressure();
    c.padTempC = navPadTempK - 273.15f;
    c.magRefStrength = nav.magStrength();
    c.magEnabled = nav.magStrength() > 0.0f;
    c.highGOk = navHighGOk;
    c.stillMs = stillMs;
    g_navCal->send(c, 0);   // never block the filter
}

/** Dynamic pressure 1/2 rho V^2, Pa: rho from the barometer and the ISA temperature at this altitude. */
static float navQbar()
{
    const float tK = navPadTempK - 0.0065f * (nav.altitude() > 0.0f ? nav.altitude() : 0.0f);
    const float rho = isfinite(navLastPressure) ? navLastPressure * 100.0f / (287.05f * tK) : NAN;
    const float v = nav.speed();
    return 0.5f * rho * v * v;
}

static void navPublish(uint64_t tUs, uint64_t periodUs, NavPhase phase, EkfTimer& timer, NavCounts& n)
{
    NavRow r{};
    r.tUs = tUs;
    r.seq = n.rows++;
    r.phase = (uint8_t)phase;
    r.inFlight = nav.inFlight();
    r.flightState = (uint8_t)flight.state();
    r.baroLocked = navBaroLocked;
    r.mach = navMach;
    r.highG = navUsingHighG;
    r.highGAccel = navHighGMag;

    // Body rates and specific force, averaged over the IMU samples since the previous row
    const float inv = navAvgN ? 1.0f / navAvgN : 0.0f;
    r.p = navRateSum[0] * inv * NavEKF::RAD2DEG;
    r.q = navRateSum[1] * inv * NavEKF::RAD2DEG;
    r.r = navRateSum[2] * inv * NavEKF::RAD2DEG;
    r.rollRate = navRollRateSum * inv;
    r.ax = navAccSum[0] * inv; r.ay = navAccSum[1] * inv; r.az = navAccSum[2] * inv;
    r.magX = navMag[0]; r.magY = navMag[1]; r.magZ = navMag[2];   // latest reading (NaN until the first)
    navRateSum = navAccSum = ekf::Vec3::zeros();
    navRollRateSum = 0.0f;
    navAvgN = 0;

    r.speed = nav.speed();
    r.pressure = navLastPressure;
    r.qbar = navQbar();

    r.tabDeg = ROLL_CTRL_ENABLE ? rollCtrl.deflection() : rollTest.deflection();
    r.tabUs = (uint16_t)servoPulseUs(ROLL_TEST_SERVOS[0]);   // first tab (the others differ only by their centers)
    r.rollTestStatus = (uint8_t)rollTest.status();
    r.rollTestDoublet = rollTest.doublet();
    r.rollCtrlStatus = (uint8_t)rollCtrl.status();
    r.rollAngle = ROLL_CTRL_ENABLE ? rollCtrl.rollDeg() : NAN;
    r.rollCmd = ROLL_CTRL_ENABLE ? rollCtrl.rollCmdDeg() : NAN;
    const ekf::Quat& q = nav.quaternion();
    r.qw = q.w; r.qx = q.x; r.qy = q.y; r.qz = q.z;
    const NavEKF::RocketAngles ang = nav.rocketAngles();
    r.roll = ang.roll; r.pitch = ang.pitch; r.yaw = ang.yaw;
    r.tilt = nav.tilt(); r.tiltAz = nav.tiltAzimuth();
    r.north = nav.north(); r.east = nav.east(); r.alt = nav.altitude();
    const ekf::Vec3& v = nav.velocityNED();
    r.vn = v[0]; r.ve = v[1]; r.vd = v[2];
    r.baroAlt = isfinite(navLastPressure) ? nav.altitudeAt(navLastPressure) : NAN;
    r.tiltStd = nav.tiltStd(); r.headingStd = nav.headingStd();
    r.altStd = nav.altitudeStd(); r.horizStd = nav.horizontalStd();
    const ekf::Vec3& ba = nav.accelBias();
    const ekf::Vec3& bg = nav.gyroBias();
    r.bax = ba[0]; r.bay = ba[1]; r.baz = ba[2];
    r.bgx = bg[0] * NavEKF::RAD2DEG; r.bgy = bg[1] * NavEKF::RAD2DEG; r.bgz = bg[2] * NavEKF::RAD2DEG;
    r.ekfLoad = periodUs ? 100.0f * timer.busyUs / (float)periodUs : 0.0f;
    r.ekfMaxUs = timer.maxUs;
    r.imuN = n.imu; r.baroN = n.baro; r.magN = n.mag;
    r.dropped = n.dropped;
    r.imuTemp = navImuTemp;
    r.baroTemp = navBaroTemp;
    timer = EkfTimer{};

    if (!g_navRows->send(r, 0)) n.dropped++;   // never block the filter
}

static void navTask(void*)
{
    const SensorStatus& on = g_status;
    const uint64_t start = time_us_64();

    // ---- 1. Average the sensors at rest, then start the filter ----
    ekf::Vec3 accSum = ekf::Vec3::zeros(), magSum = ekf::Vec3::zeros();
    ekf::Vec3 hgDiffSum = ekf::Vec3::zeros();   // ICM45686 - KX134, sampled together
    double pSum = 0.0, tSum = 0.0;
    uint32_t accN = 0, magN = 0, pN = 0, hgN = 0;
    uint64_t now = start;
    while ((now - start < (uint64_t)NAV_ALIGN_AVG_MS * 1000 || accN == 0) && now - start < 5'000'000) {
        ekf::Vec3 a, g, m, h;
        float p;
        if (on.imu && navReadImu(a, g)) {
            accSum = accSum + a;
            accN++;
            if (HIGHG_ENABLE && on.acc && navReadHighG(h)) { hgDiffSum = hgDiffSum + (a - h); hgN++; }
        }
        if (on.mag && navReadMag(m)) { magSum = magSum + m; magN++; }
        if (on.baro && navReadBaro(p)) { pSum += p; tSum += baro.getTemperature(); pN++; navLastPressure = p; }
        now = time_us_64();
    }

    NavEKF::Config cfg;
    cfg.padTemperatureK = pN ? 273.15f + (float)(tSum / pN) : 288.15f;
    cfg.magDeclinationDeg = MAG_DECLINATION_DEG;
    for (int i = 0; i < 3; i++) {
        cfg.rocketAxis[i] = ROCKET_AXIS[i];
        cfg.rocketRollRefAxis[i] = ROCKET_ROLL_REF_AXIS[i];
    }
    cfg.magFlightHeadingOnly = MAG_FLIGHT_HEADING_ONLY;
    const ekf::Vec3 accAvg = accN ? accSum * (1.0f / accN) : ekf::Vec3::zeros();

    // High-g cross-check: at rest both accelerometers measure the same 1 g, so a large difference
    // means HIGHG_AXIS / HIGHG_SIGN are wrong (or a sensor is bad): then the ICM45686 is used alone.
    if (HIGHG_ENABLE && hgN > 0) {
        const ekf::Vec3 diff = hgDiffSum * (1.0f / hgN);
        const float diffG = ekf::norm(diff) / NavEKF::G;
        navHighGOk = diffG < HIGHG_PAD_MAX_DIFF_G;
        if (navHighGOk) navHighGOffset = diff;
        printf("High-g KX134 vs ICM45686 on the pad: diff (%.3f %.3f %.3f) g -> %s\n",
               diff[0] / NavEKF::G, diff[1] / NavEKF::G, diff[2] / NavEKF::G,
               navHighGOk ? "OK, high-g takeover enabled"
                          : "TOO LARGE: check HIGHG_AXIS/HIGHG_SIGN in config.h; high-g takeover disabled");
    } else if (HIGHG_ENABLE) {
        printf("High-g KX134 not available: ICM45686 accelerometer used alone\n");
    }
    const ekf::Vec3 magAvg = magN ? magSum * (1.0f / magN) : ekf::Vec3::zeros();   // zeros = no magnetometer
    const float padP = pN ? (float)(pSum / pN) : 1013.25f;
    navPadTempK = cfg.padTemperatureK;

    if (accN == 0 || !nav.begin(padP, accAvg, magAvg, time_us_64(), cfg)) {
        printf("NavEKF did not start: %s\n", on.imu ? "no usable accelerometer reading" : "IMU not available");
        g_navFailed = true;
        vTaskDelete(nullptr);
    }

    // ---- 2. Align while still, then 3. navigate forever ----
    uint64_t alignEnd = start + (uint64_t)NAV_ALIGN_MS * 1000;   // pushed back if the board moves
    uint64_t alignMovedMsgUs = 0;
    const uint64_t idleLogPeriod = 1'000'000 / NAV_LOG_IDLE_HZ;
    const uint64_t flightLogPeriod = 1'000'000 / NAV_LOG_FLIGHT_HZ;
    const uint64_t stationaryPeriod = 1'000'000 / NAV_STATIONARY_HZ;
    const float stationaryDt = 1.0f / NAV_STATIONARY_HZ;
    uint64_t nextLog = time_us_64(), nextStationary = nextLog, lastLog = nextLog;
    NavPhase phase = NavPhase::Aligning;
    EkfTimer timer;
    NavCounts counts;
    float padPressure = padP;                    // pad hold: slowly follows the measured pressure
    float maxGyroDps = 0.0f, maxAccelDevG = 0.0f;   // pad hold / leveling: motion since the last tick
    ekf::Vec3 stillGyroRef = ekf::Vec3::zeros(), stillAccRef = ekf::Vec3::zeros();   // recent raw averages
    bool stillRefInit = false;
    uint64_t lastImuUs = 0;
    ekf::Vec3 levelAccSum = ekf::Vec3::zeros();     // leveling: accelerometer sum since the last tick
    uint32_t levelN = 0;
    float levelGyroPeak = 0.0f, levelAccPeak = 0.0f;   // leveling: recent motion, fading over LEVEL_MOTION_TAU_S
    const float levelDecay = expf(-1.0f / (NAV_STATIONARY_HZ * LEVEL_MOTION_TAU_S));
    uint32_t stateRequestsDone = 0;                 // "state" commands applied
    bool servosHeld = true;                         // servos centered by startNavigation() just before this task
    const uint64_t servosHeldSinceUs = start;
    PadIndicator padIndicator;                      // ready signal on the tabs (nav lock, pad hold)
    float indicateDeg = 0.0f;
    uint32_t padHoldStreak = 0;                     // pad hold ticks applied in a row (rocket still)
    ekf::Vec3 padAccSum = ekf::Vec3::zeros();       // pad hold tilt: accelerometer sum since the last tick
    uint32_t padAccN = 0;
    ekf::Vec3 stillMagRef = ekf::vec3(NAN, NAN, NAN);   // recent raw magnetometer average (calibration record)
    uint64_t lastMagUs = 0;
    // Pad re-calibration (PAD_RECAL_ENABLE): after the pad hold signal
    enum class Recal : uint8_t { Idle, Averaging, Settling, Done };
    Recal recal = Recal::Idle;
    uint64_t recalSinceUs = 0;                      // start of the current still averaging window
    ekf::Vec3 recalAccSum = ekf::Vec3::zeros(), recalMagSum = ekf::Vec3::zeros();
    double recalPSum = 0.0;
    uint32_t recalAccN = 0, recalMagN = 0, recalPN = 0;

    while (true) {
        now = time_us_64();
        navFeed(timer, counts);

        // Transonic barometer lockout, from the EKF's own speed
        navMach = machNumber(nav.speed(), nav.altitude(), navPadTempK);
        navBaroLocked = navMach >= BARO_LOCKOUT_MACH_MIN && navMach <= BARO_LOCKOUT_MACH_MAX;

        bool stateChanged = false;
        if (navImuNew) {
            const ekf::Vec3 a = navAccel - nav.accelBias();
            const ekf::Vec3 w = navGyro - nav.gyroBias();
            FlightInputs in;
            in.accelG = ekf::norm(a) / NavEKF::G;
            in.axialG = (a[0] * ROCKET_AXIS[0] + a[1] * ROCKET_AXIS[1] + a[2] * ROCKET_AXIS[2]) / NavEKF::G;
            in.gyroDps = ekf::norm(w) * NavEKF::RAD2DEG;
            in.altM = nav.altitude();
            in.vertSpeed = nav.verticalSpeed();

            // Motion, from the raw readings only (no bias estimates): how far this sample is from the
            // recent average. A wrong gyro/accel bias estimate can't make a still rocket look moving.
            if (!stillRefInit) {
                stillGyroRef = navGyro;
                stillAccRef = navAccel;
                stillRefInit = true;
            } else {
                const float motionDps = ekf::norm(navGyro - stillGyroRef) * NavEKF::RAD2DEG;
                const float motionG = ekf::norm(navAccel - stillAccRef) / NavEKF::G;
                if (motionDps > maxGyroDps) maxGyroDps = motionDps;
                if (motionG > maxAccelDevG) maxAccelDevG = motionG;
                float k = (float)(now - lastImuUs) * 1e-6f / STILL_REF_TAU_S;
                k = k > 1.0f ? 1.0f : k;
                stillGyroRef = stillGyroRef + (navGyro - stillGyroRef) * k;
                stillAccRef = stillAccRef + (navAccel - stillAccRef) * k;
            }
            lastImuUs = now;
            if (recal == Recal::Averaging) {   // pad re-calibration: raw averages over the still window
                recalAccSum = recalAccSum + navAccel;
                recalAccN++;
                if (isfinite(navLastPressure)) { recalPSum += navLastPressure; recalPN++; }
            }

            // Rates and accel for the log, averaged between rows
            const float rollRateDps = (w[0] * ROCKET_AXIS[0] + w[1] * ROCKET_AXIS[1] + w[2] * ROCKET_AXIS[2]) * NavEKF::RAD2DEG;
            navRateSum = navRateSum + w;
            navAccSum = navAccSum + a;
            navRollRateSum += rollRateDps;
            navAvgN++;
            levelAccSum = levelAccSum + navAccel;
            levelN++;
            if (flight.state() == FlightState::Launchpad) {   // pad hold tilt: averaged between ticks
                padAccSum = padAccSum + navAccel;
                padAccN++;
            }

            // Flight state machine, once per IMU sample after alignment
            if (phase == NavPhase::Navigating) {
                // "state" serial command (bench testing): one step per request
                if (NAV_SERIAL_STATE_CMD && navStateRequests != stateRequestsDone) {
                    stateRequestsDone++;
                    stateChanged |= flight.advance(now);
                }
                if (!(NAV_SERIAL_STATE_CMD && NAV_SERIAL_STATE_MANUAL))   // manual mode: detectors paused
                    stateChanged |= flight.update(now, in);   // the logger prints state changes (no UART time here)
                if (flight.state() != FlightState::Launchpad && !nav.inFlight()) nav.setInFlight(true);

                // Roll test: every fin tab gets the same doublet angle during coast (register writes
                // on each change, so the command lines up with this IMU sample in the log)
                if (ROLL_TEST_ENABLE) {
                    const float before = rollTest.deflection();
                    const float deg = rollTest.update(now, flight.state(), flight.stateSinceUs(), in.vertSpeed,
                                                      nav.speed(), rollRateDps);
                    if (deg != before)
                        for (int s : ROLL_TEST_SERVOS) servoWriteDeg(s, deg);
                }
                // Roll control: same tabs, same angle on each; integrates the roll angle on every sample
                if (ROLL_CTRL_ENABLE) {
                    const float before = rollCtrl.deflection();
                    const float deg = rollCtrl.update(now, flight.state(), rollRateDps, nav.speed(), navQbar());
                    if (deg != before)
                        for (int s : ROLL_TEST_SERVOS) servoWriteDeg(s, deg);
                }
            }
        }
        if (navMagNew) {   // recent raw magnetometer average (for the calibration record), ~0.5 s
            if (!isfinite(stillMagRef[0])) {
                stillMagRef = navMag;
            } else {
                float k = (float)(now - lastMagUs) * 1e-6f / 0.5f;
                k = k > 1.0f ? 1.0f : k;
                stillMagRef = stillMagRef + (navMag - stillMagRef) * k;
            }
            lastMagUs = now;
            if (recal == Recal::Averaging) { recalMagSum = recalMagSum + navMag; recalMagN++; }
        }

        // Biases frozen in flight (launch .. landed): they keep the values learned on the pad
        {
            const FlightState fs = flight.state();
            nav.setFreezeBiases(FREEZE_BIASES_IN_FLIGHT && fs != FlightState::Launchpad && fs != FlightState::Landed);
        }

        // Ready signals on the fin tabs: left-right = nav lock; a second left-right (as soon as pad
        // hold is holding) = pad hold too; a double left-right = pad re-calibration done
        bool indicating = false;
        if (SERVO_INDICATE_ENABLE && !padIndicator.done()) {
            const bool eligible = phase == NavPhase::Navigating && flight.state() == FlightState::Launchpad;
            bool lock = false;
            if (eligible) {
                const NavEKF::RocketAngles ang = nav.rocketAngles();
                lock = fabsf(ang.pitch) < NAV_LOCK_DEG && fabsf(ang.yaw) < NAV_LOCK_DEG;   // = the blue LED
            }
            const bool padHoldOk = PAD_HOLD && padHoldStreak >= NAV_STATIONARY_HZ / 2;   // held for the last 0.5 s
            const PadIndicator::Stage before = padIndicator.stage();
            const bool wasRunning = padIndicator.playing();
            float deg;
            indicating = padIndicator.update(now, eligible, lock, padHoldOk, recal == Recal::Done, deg);
            if (indicating) {
                const PadIndicator::Stage stage = padIndicator.stage();
                if (stage != before)   // one-off message (~5 ms of UART time; the filter catches up from the timestamps)
                    printf(stage == PadIndicator::Stage::LockSignal    ? "Pad signal: nav lock OK\n" :
                           stage == PadIndicator::Stage::PadHoldSignal ? "Pad signal: pad hold ON\n"
                                                                       : "Pad signal: re-calibration done\n");
                if (!wasRunning || deg != indicateDeg)
                    for (int s : ROLL_TEST_SERVOS) servoWriteDeg(s, deg);
                indicateDeg = deg;
                servosHeld = true;
            } else if (wasRunning) {   // finished (or launched mid-signal)
                if (SERVO_RELEASE_ON_PAD && flight.state() == FlightState::Launchpad) {
                    servoReleaseAll();
                    servosHeld = false;
                } else {
                    servoCenterAll();
                    servosHeld = true;
                }
            }
        }

        // Servo power: on the ground (alignment, pad, and after landing if enabled) the servos are
        // released once they've had SERVO_PAD_CENTER_MS to reach center; from launch on they are
        // driven to center and held for the flight.
        if (SERVO_RELEASE_ON_PAD && !indicating) {
            const FlightState fs = flight.state();
            const bool onGround = phase == NavPhase::Aligning || fs == FlightState::Launchpad ||
                                  (SERVO_RELEASE_AFTER_LANDING && fs == FlightState::Landed);
            if (onGround) {
                if (servosHeld && now - servosHeldSinceUs >= (uint64_t)SERVO_PAD_CENTER_MS * 1000) {
                    servoReleaseAll();
                    servosHeld = false;
                }
            } else if (!servosHeld) {
                servoCenterAll();   // launch: hold center actively for the flight
                servosHeld = true;
            }
        }

        // Pad hold: still on the pad -> zero velocity/rotation, horizontal position 0, altitude zero
        // follows the weather. Skipped (and the gyro window dropped) if the IMU moved.
        if (PAD_HOLD && phase == NavPhase::Navigating && flight.state() == FlightState::Launchpad &&
            now >= nextStationary) {
            nextStationary += stationaryPeriod;
            if (nextStationary < now) nextStationary = now + stationaryPeriod;
            const uint32_t t0 = time_us_32();
            if (maxGyroDps < PAD_STILL_GYRO_DPS && maxAccelDevG < PAD_STILL_ACCEL_G) {
                nav.stationary(now);
                nav.horizontalPosition(now, 0.0f, 0.0f, PAD_HOLD_POS_STD_M);
                if (PAD_HOLD_TILT) {
                    if (PAD_HOLD_TILT_FROM_GRAVITY) {   // tilt measured: the accelerometer points straight up
                        if (padAccN > 0) nav.gravityDirection(now, padAccSum * (1.0f / padAccN), PAD_HOLD_TILT_STD_DEG, true, true);
                    } else {                            // tilt given in config.h
                        nav.noseDirection(now, PAD_HOLD_PITCH_DEG, PAD_HOLD_YAW_DEG, PAD_HOLD_TILT_STD_DEG);
                    }
                }
                if (isfinite(navLastPressure)) {
                    padPressure += (navLastPressure - padPressure) * (stationaryDt / PAD_PRESSURE_TAU_S);
                    nav.setPadPressure(padPressure);
                }
                padHoldStreak++;
            } else {
                nav.clearStationaryWindow();
                padHoldStreak = 0;
            }
            timer.add(t0);
            maxGyroDps = maxAccelDevG = 0.0f;
            padAccSum = ekf::Vec3::zeros();   // next averaging window
            padAccN = 0;
        }

        // Pad re-calibration, after the pad hold signal: the power-up calibration again, on the rail.
        //   Averaging: NAV_ALIGN_AVG_MS of stillness (any movement starts the window over), then the
        //              filter is restarted from those averages (tilt, heading, altitude zero)
        //   Settling:  NAV_ALIGN_MS of continuous pad hold while it learns the biases, then done
        // Dropped if it launches first (only runs on the LAUNCHPAD).
        if (PAD_RECAL_ENABLE && phase == NavPhase::Navigating && flight.state() == FlightState::Launchpad) {
            switch (recal) {
                case Recal::Idle:
                    if (padIndicator.stage() == PadIndicator::Stage::Recalibrating) {
                        recal = Recal::Averaging;
                        recalSinceUs = now;
                        recalAccSum = recalMagSum = ekf::Vec3::zeros();
                        recalPSum = 0.0;
                        recalAccN = recalMagN = recalPN = 0;
                        printf("Pad re-calibration: keep the rocket still\n");
                    }
                    break;
                case Recal::Averaging:
                    if (padHoldStreak == 0) {   // moved (or not yet still): start the window over
                        recalSinceUs = now;
                        recalAccSum = recalMagSum = ekf::Vec3::zeros();
                        recalPSum = 0.0;
                        recalAccN = recalMagN = recalPN = 0;
                    } else if (now - recalSinceUs >= (uint64_t)NAV_ALIGN_AVG_MS * 1000 && recalAccN > 0) {
                        const ekf::Vec3 a = recalAccSum * (1.0f / recalAccN);
                        const ekf::Vec3 m = recalMagN ? recalMagSum * (1.0f / recalMagN) : ekf::Vec3::zeros();
                        const float p = recalPN ? (float)(recalPSum / recalPN) : padPressure;
                        if (nav.begin(p, a, m, now, cfg)) {   // restart the filter from the still averages
                            padPressure = p;
                            padHoldStreak = 0;
                            recal = Recal::Settling;
                            printf("Pad re-calibration: filter restarted, learning the biases (%.1f s still)\n",
                                   NAV_ALIGN_MS / 1e3);
                        } else {
                            recalSinceUs = now;
                        }
                    }
                    break;
                case Recal::Settling:
                    if (padHoldStreak >= (uint32_t)((uint64_t)NAV_ALIGN_MS * NAV_STATIONARY_HZ / 1000)) {
                        recal = Recal::Done;   // the indicator plays signal 3
                        navSendCal(1, now - start, stillAccRef, stillMagRef, NAV_ALIGN_MS);
                        printf("Pad re-calibration done: gyro bias (%.3f %.3f %.3f) deg/s, tilt %.2f deg\n",
                               nav.gyroBias()[0] * NavEKF::RAD2DEG, nav.gyroBias()[1] * NavEKF::RAD2DEG,
                               nav.gyroBias()[2] * NavEKF::RAD2DEG, nav.tilt());
                    }
                    break;
                case Recal::Done:
                    break;
            }
        }

        // After apogee: leveling when still, and a weak "horizontal velocity ~ 0", so a tilt error
        // can't make the horizontal velocity grow without limit (nothing else measures it)
        const bool afterApogee = phase == NavPhase::Navigating &&
                                 (flight.state() == FlightState::Descent || flight.state() == FlightState::Landed);
        if (afterApogee && now >= nextStationary) {
            nextStationary += stationaryPeriod;
            if (nextStationary < now) nextStationary = now + stationaryPeriod;
            const uint32_t t0 = time_us_32();
            // Graded, never all-or-nothing: full trust when still, less and less the more it moves.
            // m = how far past the stillness limits it moved; std grows as 1 + m^2 (m = 1 -> 1/4 weight)
            // The motion is a peak that fades over LEVEL_MOTION_TAU_S, so a swing under the parachute
            // (which briefly stops rotating at each end, where it's most tilted) keeps the weight low
            // for the whole swing
            levelGyroPeak = fmaxf(maxGyroDps, levelGyroPeak * levelDecay);
            levelAccPeak = fmaxf(maxAccelDevG, levelAccPeak * levelDecay);
            if (LEVEL_WHEN_STILL && levelN > 0) {
                const float m = fmaxf(levelGyroPeak / LEVEL_STILL_GYRO_DPS, levelAccPeak / LEVEL_STILL_ACCEL_G);
                // After landing (with the landed hold) only the attitude may change, so position stays put
                nav.gravityDirection(now, levelAccSum * (1.0f / levelN), LEVEL_STD_DEG * (1.0f + m * m),
                                     LANDED_HOLD && flight.state() == FlightState::Landed);
            }
            const bool landed = flight.state() == FlightState::Landed;
            if (landed && LANDED_HOLD) {
                // Landed hold: not moving and not rotating. Velocity firmly 0; the rotation part
                // (which also re-learns the gyro bias) is graded by recent motion like leveling, so
                // tumbling or bouncing right after touchdown isn't absorbed as gyro bias.
                const float m = levelGyroPeak / LEVEL_STILL_GYRO_DPS;
                // Only velocity and biases are corrected: position stays where it landed and attitude
                // isn't jolted by old flight errors (leveling still corrects the tilt gradually)
                nav.stationary(now, LANDED_HOLD_VEL_STD_MPS,
                               LANDED_HOLD_RATE_STD_DPS * NavEKF::DEG2RAD * (1.0f + m * m), true);
            } else {
                nav.clearStationaryWindow();   // the landed hold's gyro average starts at touchdown
                // Spread over every tick (same information as one HVEL_PRIOR_HZ update), so it's smooth
                if (HVEL_PRIOR) {
                    const float std = landed ? HVEL_LANDED_STD_MPS : HVEL_DESCENT_STD_MPS;
                    nav.horizontalVelocity(now, 0.0f, 0.0f, std * sqrtf((float)NAV_STATIONARY_HZ / HVEL_PRIOR_HZ));
                }
            }
            timer.add(t0);
            maxGyroDps = maxAccelDevG = 0.0f;
            levelAccSum = ekf::Vec3::zeros();   // next averaging window
            levelN = 0;
        } else if (!afterApogee) {
            levelAccSum = ekf::Vec3::zeros();   // only collect after apogee
            levelN = 0;
        }

        if (phase == NavPhase::Aligning) {
            if (now >= alignEnd) {
                phase = NavPhase::Navigating;
                if (NAV_FLIGHT_MODE_AFTER_ALIGN) nav.setInFlight(true);
                // One-off message (~10 ms of UART time; the filter catches up from the timestamps)
                printf("Aligned: roll %.1f pitch %.1f yaw %.1f deg, gyro bias (%.3f %.3f %.3f) deg/s. Navigating.\n",
                       nav.rocketAngles().roll, nav.rocketAngles().pitch, nav.rocketAngles().yaw, nav.gyroBias()[0] * NavEKF::RAD2DEG,
                       nav.gyroBias()[1] * NavEKF::RAD2DEG, nav.gyroBias()[2] * NavEKF::RAD2DEG);
                navSendCal(0, now - start, stillAccRef, stillMagRef, NAV_ALIGN_MS);   // -> cal/nav_cal.txt
            } else if (now >= nextStationary) {
                nextStationary += stationaryPeriod;
                const uint32_t t0 = time_us_32();
                if (maxGyroDps < PAD_STILL_GYRO_DPS && maxAccelDevG < PAD_STILL_ACCEL_G) {
                    nav.stationary(now);   // still: learn the gyro bias
                } else {
                    // Moved: don't learn the motion as gyro bias, and start the alignment time over
                    nav.clearStationaryWindow();
                    alignEnd = now + (uint64_t)NAV_ALIGN_MS * 1000;
                    if (now - alignMovedMsgUs >= 2'000'000) {   // one line every 2 s at most (UART time)
                        alignMovedMsgUs = now;
                        printf("Alignment: board moved (%.1f deg/s, %.2f g), restarting %.1f s - keep it still\n",
                               maxGyroDps, maxAccelDevG, NAV_ALIGN_MS / 1e3);
                    }
                }
                timer.add(t0);
                maxGyroDps = maxAccelDevG = 0.0f;
            }
        }

        // Log fast in flight, slowly on the pad / landed; a state change is logged immediately
        const FlightState fs = flight.state();
        const bool flying = phase == NavPhase::Navigating && fs != FlightState::Launchpad && fs != FlightState::Landed;
        const uint64_t logPeriod = flying ? flightLogPeriod : idleLogPeriod;
        if (stateChanged) nextLog = now;
        if (now >= nextLog) {
            nextLog += logPeriod;
            if (nextLog < now) nextLog = now + logPeriod;   // after a slow period or a state change
            navPublish(now - start, now - lastLog, phase, timer, counts);
            lastLog = now;
        }
    }
}

static void writeNavHeader()
{
    logFile.writeHeader({
        "t_us", "seq", "phase", "in_flight", "flight_state", "mach", "baro_locked", "high_g", "high_g_accel_g",
        "p_dps", "q_dps", "r_dps", "roll_rate_dps", "ax_mps2", "ay_mps2", "az_mps2",
        "mag_x_G", "mag_y_G", "mag_z_G",
        "speed_mps", "pressure_mbar", "qbar_pa", "tab_deg", "tab_us", "roll_test", "doublet",
        "roll_ctrl", "roll_angle_deg", "roll_cmd_deg",
        "qw", "qx", "qy", "qz", "roll_deg", "pitch_deg", "yaw_deg", "tilt_deg", "tilt_az_deg",
        "north_m", "east_m", "alt_m", "vn_mps", "ve_mps", "vd_mps", "baro_alt_m",
        "tilt_std_deg", "heading_std_deg", "alt_std_m", "horiz_std_m",
        "ba_x_mps2", "ba_y_mps2", "ba_z_mps2", "bg_x_dps", "bg_y_dps", "bg_z_dps",
        "ekf_load_pct", "ekf_max_us", "imu_n", "baro_n", "mag_n", "dropped",
        "imu_temp_c", "baro_temp_c", "board_temp_c", "bus_v", "current_ma", "power_mw",
    });
}

bool startNavigation()
{
    // Created here, after the speed test's tasks are gone, so their stacks are back in the heap
    if (!g_navRows) g_navRows = new rtos::Queue<NavRow>(NAV_QUEUE_LEN);
    if (!g_navCal) g_navCal = new rtos::Queue<NavCalRecord>(4);
    if (!g_navRows->valid()) panic("not enough FreeRTOS heap for the navigation queue");

    navFileOk = createLogFile(NAV_LOG_PREFIX, navLogName, sizeof navLogName);
    if (navFileOk) writeNavHeader();

    servoInit();   // every servo to its center (the roll test moves ROLL_TEST_SERVOS during coast)
    printf("\nNavigation: keep the board still for %.1f s to align\n", NAV_ALIGN_MS / 1e3);
    if (NAV_SERIAL_STATE_CMD)
        printf("Serial command on: send \"state\" to step the flight state%s\n",
               NAV_SERIAL_STATE_MANUAL ? " (automatic detection paused)" : "");
    if (navFileOk) printf("Starting write: %s\n", navLogName);
    rtos::spawn(navTask, "nav", NAV_STACK_WORDS, NAV_PRIORITY, nullptr, NAV_CORE);
    return navFileOk;
}

// ============================================================================
// Navigation logger (the calling task, core 1), forever
// ============================================================================
// TMP117 board temperature and INA219 power, read by the logger (core 1) at NAV_TEMP_HZ / NAV_POWER_HZ
static AuxReadings navAux;
static AuxPoller navAuxPoller;

static void pollAux()
{
    navAuxPoller.poll(navAux);
}

static void writeNavRow(const NavRow& r)
{
    logFile.add(r.tUs).add(r.seq).add((uint32_t)r.phase).add((uint32_t)r.inFlight)
           .add((uint32_t)r.flightState).add(r.mach, 3).add((uint32_t)r.baroLocked)
           .add((uint32_t)r.highG).add(r.highGAccel, 2)
           .add(r.p, 2).add(r.q, 2).add(r.r, 2).add(r.rollRate, 2)
           .add(r.ax, 3).add(r.ay, 3).add(r.az, 3)
           .add(r.magX, 5).add(r.magY, 5).add(r.magZ, 5)
           .add(r.speed, 2).add(r.pressure, 3).add(r.qbar, 1)
           .add(r.tabDeg, 2).add((uint32_t)r.tabUs).add((uint32_t)r.rollTestStatus).add((uint32_t)r.rollTestDoublet)
           .add((uint32_t)r.rollCtrlStatus).add(r.rollAngle, 2).add(r.rollCmd, 2)
           .add(r.qw, 6).add(r.qx, 6).add(r.qy, 6).add(r.qz, 6)
           .add(r.roll, 2).add(r.pitch, 2).add(r.yaw, 2).add(r.tilt, 2).add(r.tiltAz, 1)
           .add(r.north, 3).add(r.east, 3).add(r.alt, 3).add(r.vn, 3).add(r.ve, 3).add(r.vd, 3)
           .add(r.baroAlt, 2)
           .add(r.tiltStd, 3).add(r.headingStd, 3).add(r.altStd, 3).add(r.horizStd, 3)
           .add(r.bax, 4).add(r.bay, 4).add(r.baz, 4).add(r.bgx, 4).add(r.bgy, 4).add(r.bgz, 4)
           .add(r.ekfLoad, 1).add(r.ekfMaxUs).add(r.imuN).add(r.baroN).add(r.magN).add(r.dropped)
           .add(r.imuTemp, 2).add(r.baroTemp, 2).add(navAux.boardTemp, 3)
           .add(navAux.busV, 3).add(navAux.currentMa, 1).add(navAux.powerMw, 1)
           .endRow();
}

/** Appends one navigation calibration block to NAV_CAL_FILE ("key = value", one per line). */
static void writeNavCal(const NavCalRecord& c)
{
    if (!(sd.isMounted() || sd.begin())) return;
    if (!sd.exists(CAL_DIR)) sd.mkdir(CAL_DIR);
    SDFile f(NAV_CAL_FILE, SDFile::Mode::Append);
    if (!f) {
        printf("[nav] could not write %s\n", NAV_CAL_FILE);
        return;
    }
    auto norm3 = [](const float* v) { return sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); };
    f.printf("\n==== navigation calibration: %s ====\n", c.kind == 0 ? "power-up alignment" : "pad re-calibration");
    f.printf("nav_log = %s\n", navFileOk ? navLogName : "(none)");
    f.printf("time_s = %.3f   # since navigation started\n", (double)(c.tUs * 1e-6));
    f.printf("still_time_s = %.1f\n", (double)(c.stillMs / 1e3f));
    f.printf("# Biases (IMU axes: +x board right, +y nose, +z out of the board)\n");
    f.printf("gyro_bias_x_dps = %.4f\ngyro_bias_y_dps = %.4f\ngyro_bias_z_dps = %.4f\n",
             (double)c.gyroBiasDps[0], (double)c.gyroBiasDps[1], (double)c.gyroBiasDps[2]);
    f.printf("accel_bias_x_mps2 = %.4f\naccel_bias_y_mps2 = %.4f\naccel_bias_z_mps2 = %.4f\n",
             (double)c.accelBias[0], (double)c.accelBias[1], (double)c.accelBias[2]);
    f.printf("# Attitude (rocket angles as logged; yaw = lean toward north, pitch = toward east)\n");
    f.printf("roll_deg = %.2f\npitch_deg = %.2f\nyaw_deg = %.2f\ntilt_deg = %.2f\ntilt_azimuth_deg = %.1f\n",
             (double)c.roll, (double)c.pitch, (double)c.yaw, (double)c.tilt, (double)c.tiltAz);
    f.printf("tilt_std_deg = %.3f\nheading_std_deg = %.3f\n", (double)c.tiltStd, (double)c.headingStd);
    f.printf("pad_tilt_source = %s\n", !PAD_HOLD_TILT ? "none" : PAD_HOLD_TILT_FROM_GRAVITY ? "gravity" : "config.h pitch/yaw");
    f.printf("# Barometer\n");
    f.printf("pad_pressure_mbar = %.3f\npad_temp_c = %.2f\n", (double)c.padPressure, (double)c.padTempC);
    f.printf("# Raw sensor averages over the last ~2 s (IMU axes)\n");
    f.printf("accel_avg_x_mps2 = %.4f\naccel_avg_y_mps2 = %.4f\naccel_avg_z_mps2 = %.4f\naccel_avg_g = %.5f\n",
             (double)c.accelAvg[0], (double)c.accelAvg[1], (double)c.accelAvg[2], (double)(norm3(c.accelAvg) / NavEKF::G));
    f.printf("mag_avg_x_G = %.5f\nmag_avg_y_G = %.5f\nmag_avg_z_G = %.5f\nmag_avg_G = %.5f\n",
             (double)c.magAvg[0], (double)c.magAvg[1], (double)c.magAvg[2], (double)norm3(c.magAvg));
    f.printf("# Magnetometer\n");
    f.printf("mag_in_use = %s\nmag_ref_strength_G = %.5f\nmag_flight_mode = %s\n", c.magEnabled ? "yes" : "no",
             (double)c.magRefStrength, MAG_FLIGHT_HEADING_ONLY ? "heading only" : "3D direction");
    f.printf("mag_cal = %s\n", g_magCal.loaded ? MAG_CAL_FILE : "none (uncalibrated)");
    f.printf("mag_hard_iron_x_G = %.5f\nmag_hard_iron_y_G = %.5f\nmag_hard_iron_z_G = %.5f   # sensor axes\n",
             (double)g_magCal.hard[0], (double)g_magCal.hard[1], (double)g_magCal.hard[2]);
    f.printf("mag_soft_iron_scale_x = %.4f\nmag_soft_iron_scale_y = %.4f\nmag_soft_iron_scale_z = %.4f\n",
             (double)g_magCal.soft[0], (double)g_magCal.soft[1], (double)g_magCal.soft[2]);
    f.printf("# High-g accelerometer (KX134)\n");
    f.printf("highg_takeover = %s\nhighg_offset_x_mps2 = %.4f\nhighg_offset_y_mps2 = %.4f\nhighg_offset_z_mps2 = %.4f\n",
             c.highGOk ? "enabled" : "disabled", (double)c.highGOffset[0], (double)c.highGOffset[1], (double)c.highGOffset[2]);
    f.printf("# Settings\nfreeze_biases_in_flight = %s\nstill_limits = %.1f deg/s, %.3f g\n",
             FREEZE_BIASES_IN_FLIGHT ? "yes" : "no", (double)PAD_STILL_GYRO_DPS, (double)PAD_STILL_ACCEL_G);
    f.close();
    printf("[nav] %s saved to %s\n", c.kind == 0 ? "alignment" : "pad re-calibration", NAV_CAL_FILE);
}

/**
 * Total nav rows that never made it to the SD card so far: rows dropped because the logger fell
 * behind (queue full) plus failed SD writes.
 */
static unsigned long navDroppedTotal(const NavRow& r)
{
    return (unsigned long)r.dropped + (navFileOk ? (unsigned long)logFile.errorCount() : 0ul);
}

/** One status line: flight state, altitude, attitude, IMU rate and average EKF load since the previous status. */
static void printNavStatus(const NavRow& r, const NavRow& prev, float avgLoad)
{
    const double dt = (r.tUs - prev.tUs) * 1e-6;
    const double imuHz = dt > 0 ? (r.imuN - prev.imuN) / dt : 0.0;
    printf("[nav %7.1f s] %s | alt %7.2f m (1-sigma %.2f) vs %6.1f m/s M %.2f%s | roll %6.1f pitch %6.1f yaw %5.1f"
           " tilt %5.1f deg | IMU %.0f Hz, EKF %.0f%% of core 0 | SD rows dropped %lu (queue %lu, write errors %lu)"
           " | radio %lu sent\n",
           r.tUs * 1e-6, flightStateName((FlightState)r.flightState), r.alt, r.altStd, -r.vd, r.mach,
           r.baroLocked ? " (baro off)" : r.highG ? " (high-g)" : "", r.roll, r.pitch, r.yaw, r.tilt, imuHz,
           avgLoad, navDroppedTotal(r), (unsigned long)r.dropped,
           navFileOk ? (unsigned long)logFile.errorCount() : 0ul, (unsigned long)telemetrySent());
}

/** One serial-plotter line: altitude (z up, m), orientation (deg) and total SD rows dropped. */
static void printNavPlot(const NavRow& r)
{
    if constexpr (NAV_PLOT_TELEPLOT) {
        printf(">z:%.3f\n>roll:%.2f\n>pitch:%.2f\n>yaw:%.2f\n>dropped:%lu\n", r.alt, r.roll, r.pitch, r.yaw,
               navDroppedTotal(r));
    } else {
        printf("z:%.3f,roll:%.2f,pitch:%.2f,yaw:%.2f,dropped:%lu\n", r.alt, r.roll, r.pitch, r.yaw,
               navDroppedTotal(r));
    }
}

void navLoggerLoop()
{
    constexpr bool plotting = NAV_PLOT_HZ > 0;
    constexpr uint64_t plotPeriodUs = plotting ? 1'000'000ull / NAV_PLOT_HZ : 0;
    constexpr bool statusOn = NAV_STATUS_PERIOD_MS > 0 && !plotting;   // text lines would confuse the plotter

    NavRow r, prevStatus{};
    uint8_t lastFlightState = (uint8_t)FlightState::Launchpad;
    uint8_t lastRollTest = (uint8_t)RollTest::Status::Waiting;
    uint8_t lastRollCtrl = (uint8_t)RollControl::Status::Waiting;
    float loadSum = 0.0f;
    uint32_t loadN = 0;
    bool havePrev = false;
    uint64_t nextStatusUs = (uint64_t)NAV_STATUS_PERIOD_MS * 1000;
    uint64_t nextPlotUs = 0;

    while (true) {
        pollAux();   // TMP117 + INA219 on I2C: only this task uses them during navigation
        NavCalRecord cal;
        while (g_navCal && g_navCal->receive(cal, 0)) writeNavCal(cal);   // calibration snapshots -> cal/
        // Wait no longer than the faster I2C poll period, so they keep their rates on the pad too
        // (rows only every 1/NAV_LOG_IDLE_HZ there)
        constexpr uint32_t auxHz = NAV_POWER_HZ > NAV_TEMP_HZ ? NAV_POWER_HZ : NAV_TEMP_HZ;
        constexpr uint32_t waitMs = auxHz >= 1000 ? 1 : 1000 / auxHz;
        if (!g_navRows->receive(r, waitMs)) {
            if (g_navFailed && navFileOk) {   // nothing will ever arrive: close the empty log
                logFile.close();
                navFileOk = false;
            }
            continue;
        }
        if (navFileOk) writeNavRow(r);   // CSVWriter syncs to the card every second
        telemetryUpdate(r, navFileOk && logFile.errorCount() == 0);   // the radio sends the newest row

        // "state" serial command (bench testing): ask the nav task for the next flight state
        if constexpr (NAV_SERIAL_STATE_CMD) {
            static SerialLineReader cmd(300, /*echo*/ false);
            char line[32];
            if (cmd.poll(line, sizeof line)) {
                if (strcasecmp(line, "state") != 0) {
                    printf("[nav] unknown command \"%s\" (send \"state\")\n", line);
                } else if (r.phase != (uint8_t)NavPhase::Navigating) {
                    printf("[nav] \"state\" ignored: still aligning\n");
                } else if (r.flightState == (uint8_t)FlightState::Landed) {
                    printf("[nav] \"state\" ignored: already LANDED\n");
                } else {
                    navStateRequests = navStateRequests + 1;
                    printf("[nav] \"state\" received: advancing from %s\n", flightStateName((FlightState)r.flightState));
                }
            }
        }

        if (r.flightState != lastFlightState) {
            lastFlightState = r.flightState;
            printf("[nav %7.1f s] STATE -> %s (alt %.1f m, vs %.1f m/s, M %.2f)\n", r.tUs * 1e-6,
                   flightStateName((FlightState)r.flightState), r.alt, -r.vd, r.mach);
        }
        if (r.rollTestStatus != lastRollTest) {
            lastRollTest = r.rollTestStatus;
            printf("[nav %7.1f s] ROLL TEST -> %s (doublet %u, speed %.1f m/s, qbar %.0f Pa, roll rate %.0f deg/s)\n",
                   r.tUs * 1e-6, rollTestStatusName((RollTest::Status)r.rollTestStatus), r.rollTestDoublet,
                   r.speed, r.qbar, r.rollRate);
        }
        if (r.rollCtrlStatus != lastRollCtrl) {
            lastRollCtrl = r.rollCtrlStatus;
            printf("[nav %7.1f s] ROLL CTRL -> %s (roll %.0f deg, cmd %.0f deg, speed %.1f m/s, qbar %.0f Pa, roll rate %.0f deg/s)\n",
                   r.tUs * 1e-6, rollControlStatusName((RollControl::Status)r.rollCtrlStatus), r.rollAngle, r.rollCmd,
                   r.speed, r.qbar, r.rollRate);
        }

        // Blue LED = nav lock: aligned and navigating, with pitch and yaw both within NAV_LOCK_DEG
        ledSet(LED_BLUE, r.phase == (uint8_t)NavPhase::Navigating &&
                         fabsf(r.pitch) < NAV_LOCK_DEG && fabsf(r.yaw) < NAV_LOCK_DEG);

        loadSum += r.ekfLoad;
        loadN++;
        if (!havePrev) { prevStatus = r; havePrev = true; }
        if (plotting && r.phase == (uint8_t)NavPhase::Navigating && r.tUs >= nextPlotUs) {
            // Skip ahead rather than catching up if rows arrive late
            nextPlotUs = (nextPlotUs + plotPeriodUs > r.tUs) ? nextPlotUs + plotPeriodUs : r.tUs + plotPeriodUs;
            printNavPlot(r);
        }

        if (statusOn && r.tUs >= nextStatusUs) {
            nextStatusUs += (uint64_t)NAV_STATUS_PERIOD_MS * 1000;
            printNavStatus(r, prevStatus, loadN ? loadSum / loadN : 0.0f);
            prevStatus = r;
            loadSum = 0.0f;
            loadN = 0;
        }
    }
}
