#pragma once
#include <Arduino.h>

const int STEP_PIN = 2;
const int DIR_PIN  = 3;
const int EN_PIN   = 4;
const int ENDSTOP_MIN_PIN = 5; 
const int ENDSTOP_MAX_PIN = 6;
constexpr int ENDSTOP_ACTIVE_LEVEL = LOW;

const int AS5048A_CS_PIN = 10; // cs for pin agnle sensor as5048

// ---- Mechanics --------------------------------------------------------------
constexpr float PULLEY_TEETH             = 20.0f;
constexpr float BELT_PITCH_M             = 0.002f;                       // GT2
constexpr float MOVE_PER_REV_M           = PULLEY_TEETH * BELT_PITCH_M;  // 0.040 m
constexpr int   MOTOR_FULL_STEPS_PER_REV = 200;
constexpr int   MICROSTEPS               = 8;
constexpr float STEPS_PER_M =
    (float)(MOTOR_FULL_STEPS_PER_REV * MICROSTEPS) / MOVE_PER_REV_M;
constexpr bool  DIR_INVERT               = true;  // flip if +s moves toward the MIN switch

// Distance from the MIN switch trigger point to the MAX switch trigger point.
constexpr float SOFT_MARGIN_M = 0.010f;
constexpr float SOFT_MIN_M    = SOFT_MARGIN_M;


// ---- Motion limits (enforced inside Axis) ------------------------------------
constexpr float V_MAX = 2.0f;   // m/s    (also clamped to what the step ISR can generate, 100 kHz, 8 uSteps -> ca 2.25 m/s)
constexpr float A_MAX = 8.0f;   // m/s^2  
// ---- Homing -------------------------------------------------------------------
constexpr float    HOME_SPEED_M_S     = 0.04f;
constexpr float    HOME_ACCEL_M_S2    = 0.5f;
constexpr uint32_t HOME_TIMEOUT_MS    = 60000;

// ---- Timing -------------------------------------------------------------------
constexpr uint32_t CONTROL_HZ          = 1000;
constexpr uint32_t CONTROL_PERIOD_US   = 1000000UL / CONTROL_HZ;
constexpr float    CONTROL_DT          = 1.0f / (float)CONTROL_HZ;
constexpr uint32_t STEP_ISR_HZ         = 100000;   // max step rate is a bit below this
constexpr uint32_t BACKGROUND_GUARD_US = 150;     // background work only if this much time is left before the next tick

// ---- Pin sensor (AS5048A over SPI) -------------------------------------------
const uint32_t     SPI_CLOCK_HZ = 1000000;   // 1 MHz
constexpr float    PIN_SIGN               = -1.0f;     // +1 or -1, theta > 0; lean towards positive direction
constexpr float    PIN_VEL_FILTER_TAU_S   = 0.004f;   // low-pass on the velocity estimate
constexpr float    PIN_ANGLE_LIMIT_RAD    = 0.45f;    // ~26 deg: balancing is aborted beyond this

// ---- TMC2209 driver settings --------------------------------------------------
constexpr uint32_t TMC_UART_BAUD       = 115200;
constexpr int      RUN_CURRENT_PERCENT = 40;
constexpr int      HOLD_CURRENT_PERCENT = 20;

// ---- Tracking controller (PD + acceleration feedforward on the wagon) ------------
constexpr float TRACK_WN_RAD_S = 2.0f * 3.14159265f * 4.0f;   // 4 Hz natural frequency
constexpr float TRACK_ZETA     = 1.0f;
constexpr float TRACK_KP       = TRACK_WN_RAD_S * TRACK_WN_RAD_S;
constexpr float TRACK_KD       = 2.0f * TRACK_ZETA * TRACK_WN_RAD_S;

// ---- Sine experiment ------------------------------------------------------------
constexpr float SINE_RAMP_S = 1.0f;   // smooth amplitude fade-in so the motion starts gently


// ---- Trajectories for the balancing pin ------------------------------------------------------------
constexpr float GRAVITY          = 9.81f;
constexpr float PIN_L_EFF_M     = 0.205f;
constexpr float PIN_SINE_RAMP_S = 2.0f;           // fade-in and fade-out
constexpr float PIN_REF_ACC_MAX = 0.8f * A_MAX;   // the rest is left for corrections

// ---- Logging ----------------------------------------------------------------------
constexpr int LOG_BUFFER_SAMPLES = 512;
