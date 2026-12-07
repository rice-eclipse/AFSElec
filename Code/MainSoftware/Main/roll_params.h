/**
 * roll_params.h - The rocket's measured roll response, used by the roll test and the roll controller.
 *
 * WRITTEN BY AFS_Matlab/FinTabSim/afs_fit_roll_test.m. To update it after a roll-test flight:
 *     afs_fit_roll_test('path/to/nav_NNN.csv')      (in MATLAB, from AFS_Matlab/FinTabSim)
 * then rebuild the firmware. Edit by hand only if you know why.
 *
 * Model (all four tabs at the same angle tab_deg; roll rate p in deg/s about the nose axis):
 *     roll_accel = B_DELTA*qbar*tab_deg - B_P*(qbar/V)*p + B_0*qbar        [deg/s^2]
 * so at a held tab angle the roll rate settles at
 *     p = RATE_PER_DEG_PER_MPS * V * (tab_deg - TRIM_DEG)
 */
#pragma once

// false: prior from the MATLAB sim, not measured. The tab direction (sign) is NOT known, so the
// roll controller refuses to build with these values (see ROLL_CTRL_ALLOW_PRIOR in config.h).
constexpr bool        ROLL_FIT_MEASURED = false;
constexpr const char* ROLL_FIT_SOURCE   = "prior: MATLAB FinTabSim (tauTab 0.30, Ixx 1.5e-3), not measured";

constexpr float ROLL_FIT_B_DELTA  = 2.237f;    // (deg/s^2) per (deg of tab * Pa)
constexpr float ROLL_FIT_B_P      = 0.6233f;   // m^2/kg, roll damping: (1/s) per (Pa / (m/s))
constexpr float ROLL_FIT_B_0      = 0.0f;      // (deg/s^2) per Pa, built-in roll (fin cant); unknown before a flight

// Derived (what the controller and the roll test use)
constexpr float ROLL_FIT_RATE_PER_DEG_PER_MPS = 3.589f;   // = B_DELTA/B_P: steady roll rate, (deg/s) per deg of tab per m/s
constexpr float ROLL_FIT_TRIM_DEG             = 0.0f;     // = -B_0/B_DELTA: tab angle that cancels the built-in roll

// Fit quality (informational)
constexpr float ROLL_FIT_SERVO_DELAY_MS = 0.0f;   // best-fit delay from commanded to effective tab angle
constexpr float ROLL_FIT_R2             = 0.0f;   // share of the roll acceleration the model explains
constexpr int   ROLL_FIT_DOUBLETS       = 0;      // doublets used
