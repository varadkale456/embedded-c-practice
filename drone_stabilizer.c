/*
 * Quadcopter roll stabilizer with wind-gust compensation (host simulation)
 *
 * Build:  gcc -std=c11 -Wall -Wextra -O2 drone_stabilizer.c -o drone_stabilizer -lm
 * Run:    ./drone_stabilizer          (demo)
 *         ./drone_stabilizer --test   (regression self-test, exit code 0 = pass)
 *
 * Structure (each 4 ms tick):
 *   1. airframe_step()            -- SIMULATED physics + sensors (host only, uses float)
 *   2. flight_control_loop_step() -- FIRMWARE logic (integer-only, no printf)
 */
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include <stddef.h>

/* ---------------------------------------------------------------------------
 * Simulated hardware registers
 * ------------------------------------------------------------------------- */
volatile int16_t  IMU_ROLL_ANGLE_DEG10  = 0;     /* tenths of a degree           */
volatile int16_t  IMU_ROLL_RATE_DEG10PS = 0;     /* tenths of a degree / second  */
volatile uint16_t ESC_PWM_LEFT_MOTORS   = 1000;  /* us */
volatile uint16_t ESC_PWM_RIGHT_MOTORS  = 1000;  /* us */
volatile uint8_t  FLIGHT_STATUS_REG     = 0x00;

#define STATUS_ARMED_BIT      (1U << 0)
#define STATUS_WIND_ALERT_BIT (1U << 1)
#define STATUS_FAILSAFE_BIT   (1U << 2)  /* latched until explicit reset */

#define LOOP_HZ        250
#define LOOP_DT_S      (1.0f / (float)LOOP_HZ)

#define PWM_MIN_IDLE   1000U
#define PWM_HOVER_BASE 1500U
#define PWM_MAX_LIMIT  2000U

/* Thresholds (tenths of a degree) */
#define WIND_ALERT_SET_DEG10    150   /* alert on  above 15.0 deg          */
#define WIND_ALERT_CLEAR_DEG10  120   /* alert off below 12.0 deg (hysteresis) */
#define FAILSAFE_DEG10          450   /* cut motors above 45.0 deg         */
#define PREARM_MAX_TILT_DEG10    50   /* refuse to arm if tilted > 5.0 deg */

/* PID gains, fixed-point, scale = 1000.
 *   P : us per tenth-degree of error
 *   I : us per (tenth-degree * tick) of accumulated error
 *   D : us per (tenth-degree/s) of gyro rate (derivative on measurement) */
#define GAIN_SCALE  1000
#define KP_GAIN     3000
#define KI_GAIN     12
#define KD_GAIN     600

#define INTEGRAL_LIMIT 8000   /* caps I contribution at KI*limit/1000 = 96 us */

typedef struct {
    int32_t integral_error;
    int16_t target_angle_deg10;
} PID_Controller_t;

/* ---------------------------------------------------------------------------
 * Helpers
 * ------------------------------------------------------------------------- */
static int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static uint16_t clamp_pwm(int32_t pwm) {
    return (uint16_t)clamp_i32(pwm, (int32_t)PWM_MIN_IDLE, (int32_t)PWM_MAX_LIMIT);
}

static int32_t abs_i32(int32_t v) { return v < 0 ? -v : v; }

static void motors_idle(void) {
    ESC_PWM_LEFT_MOTORS  = PWM_MIN_IDLE;
    ESC_PWM_RIGHT_MOTORS = PWM_MIN_IDLE;
}

/* ---------------------------------------------------------------------------
 * Simulated airframe (host only). Replaces the original "add wind directly to
 * the angle register" shortcut with real dynamics: wind and motor thrust
 * produce angular ACCELERATION; the gyro and angle are integrated from that.
 * ------------------------------------------------------------------------- */
typedef struct { float angle_deg; float rate_dps; } Airframe_t;

#define MOTOR_AUTHORITY_DPS2_PER_US 1.2f   /* roll accel per us of L/R difference */
#define AERO_DAMPING_PER_S          0.3f

static int16_t sat_i16(float v) {
    if (v >  32767.0f) return  32767;
    if (v < -32768.0f) return -32768;
    return (int16_t)lroundf(v);
}

static void airframe_step(Airframe_t *f, float wind_accel_dps2) {
    /* Right motors faster than left -> right side lifts -> angle decreases. */
    float diff_us = (float)ESC_PWM_RIGHT_MOTORS - (float)ESC_PWM_LEFT_MOTORS;
    float accel   = wind_accel_dps2
                  - MOTOR_AUTHORITY_DPS2_PER_US * diff_us
                  - AERO_DAMPING_PER_S * f->rate_dps;

    f->rate_dps  += accel * LOOP_DT_S;
    f->angle_deg += f->rate_dps * LOOP_DT_S;

    IMU_ROLL_ANGLE_DEG10  = sat_i16(f->angle_deg * 10.0f);   /* saturate, never wrap */
    IMU_ROLL_RATE_DEG10PS = sat_i16(f->rate_dps  * 10.0f);
}

/* ---------------------------------------------------------------------------
 * Arming / reset (explicit, guarded)
 * ------------------------------------------------------------------------- */
bool flight_arm_request(PID_Controller_t *pid) {
    if (FLIGHT_STATUS_REG & STATUS_FAILSAFE_BIT)             return false; /* needs reset */
    if (abs_i32(IMU_ROLL_ANGLE_DEG10) > PREARM_MAX_TILT_DEG10) return false; /* not level */
    pid->integral_error = 0;
    FLIGHT_STATUS_REG |= STATUS_ARMED_BIT;
    return true;
}

void flight_clear_failsafe(void) {   /* call only on the ground, after inspection */
    FLIGHT_STATUS_REG = 0x00;
    motors_idle();
}

/* ---------------------------------------------------------------------------
 * 250 Hz control step (firmware logic: integer math only)
 * ------------------------------------------------------------------------- */
void flight_control_loop_step(PID_Controller_t *pid) {
    /* Snapshot volatile registers once so every calculation sees one consistent sample. */
    const uint8_t status = FLIGHT_STATUS_REG;
    const int32_t angle  = IMU_ROLL_ANGLE_DEG10;
    const int32_t rate   = IMU_ROLL_RATE_DEG10PS;
    uint8_t new_status   = status;

    if ((status & STATUS_ARMED_BIT) == 0U) {
        motors_idle();
        pid->integral_error = 0;                       /* no stale integral on re-arm */
        FLIGHT_STATUS_REG = (uint8_t)(status & ~STATUS_WIND_ALERT_BIT);
        return;
    }

    /* Failsafe: latch, disarm, cut motors. */
    if (abs_i32(angle) > FAILSAFE_DEG10) {
        FLIGHT_STATUS_REG = (uint8_t)((status | STATUS_FAILSAFE_BIT) & ~STATUS_ARMED_BIT
                                      & ~STATUS_WIND_ALERT_BIT);
        motors_idle();
        pid->integral_error = 0;
        return;
    }

    /* Wind alert with hysteresis (no flicker around the threshold). */
    if (abs_i32(angle) > WIND_ALERT_SET_DEG10) {
        new_status |= STATUS_WIND_ALERT_BIT;
    } else if (abs_i32(angle) < WIND_ALERT_CLEAR_DEG10) {
        new_status &= (uint8_t)~STATUS_WIND_ALERT_BIT;
    }

    /* PID. Error = target - measured. */
    const int32_t error = (int32_t)pid->target_angle_deg10 - angle;

    pid->integral_error = clamp_i32(pid->integral_error + error,
                                    -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

    const int32_t p_term = (KP_GAIN * error)                  / GAIN_SCALE;
    const int32_t i_term = (KI_GAIN * pid->integral_error)    / GAIN_SCALE;
    const int32_t d_term = (KD_GAIN * rate)                   / GAIN_SCALE;  /* on measurement */

    const int32_t correction = p_term + i_term - d_term;

    /* Differential thrust: positive angle (right side down) -> negative correction
     * -> right motors speed up, left motors slow down. */
    ESC_PWM_LEFT_MOTORS  = clamp_pwm((int32_t)PWM_HOVER_BASE + correction);
    ESC_PWM_RIGHT_MOTORS = clamp_pwm((int32_t)PWM_HOVER_BASE - correction);

    FLIGHT_STATUS_REG = new_status;
}

/* ---------------------------------------------------------------------------
 * Demo
 * ------------------------------------------------------------------------- */
static void print_telemetry(unsigned tick, const char *event) {
    printf("Tick %03u | %-24s | Tilt: %+6.1f deg | Rate: %+7.1f dps | L: %4uus R: %4uus | Status: 0x%02X\n",
           tick, event,
           (double)IMU_ROLL_ANGLE_DEG10 / 10.0,
           (double)IMU_ROLL_RATE_DEG10PS / 10.0,
           (unsigned)ESC_PWM_LEFT_MOTORS, (unsigned)ESC_PWM_RIGHT_MOTORS,
           (unsigned)FLIGHT_STATUS_REG);
}

/* Wind disturbance as angular acceleration (deg/s^2) vs. time (ticks, 4 ms each). */
static float wind_profile(unsigned t, const char **event) {
    if (t < 50)  { *event = "Calm hover";            return 0.0f;    }
    if (t < 100) { *event = "Crosswind gust LEFT";   return -400.0f; }
    if (t < 150) { *event = "Recovering";            return 0.0f;    }
    if (t < 200) { *event = "Reverse gust RIGHT";    return 300.0f;  }
    if (t < 300) { *event = "Recovering";            return 0.0f;    }
    if (t < 330) { *event = "Violent gust (fault)";  return 6000.0f; }
    *event = "Post-failsafe";                         return 0.0f;
}

/* ---------------------------------------------------------------------------
 * Regression self-test: guards the sign convention between the mixer and the
 * airframe model, plus failsafe latching.
 * ------------------------------------------------------------------------- */
static void reset_sim_state(void) {
    FLIGHT_STATUS_REG = 0x00;
    IMU_ROLL_ANGLE_DEG10 = 0;
    IMU_ROLL_RATE_DEG10PS = 0;
    motors_idle();
}

/* Constant disturbance: angle must move in the wind's direction, the mixer must
 * push back (right > left for positive tilt), and the loop must stay bounded. */
static bool selftest_wind_case(float wind_dps2, int expected_sign) {
    PID_Controller_t pid = { 0, 0 };
    Airframe_t frame = { 0.0f, 0.0f };
    int32_t peak = 0;

    reset_sim_state();
    if (!flight_arm_request(&pid)) return false;

    for (unsigned t = 0; t < 500; t++) {
        airframe_step(&frame, wind_dps2);
        flight_control_loop_step(&pid);
        int32_t a = IMU_ROLL_ANGLE_DEG10;
        if (abs_i32(a) > abs_i32(peak)) peak = a;
    }

    const int32_t final_angle = IMU_ROLL_ANGLE_DEG10;
    const bool right_down     = expected_sign > 0;
    const bool direction_ok   = (peak * expected_sign) > 0;
    const bool mixer_ok       = right_down ? (ESC_PWM_RIGHT_MOTORS > ESC_PWM_LEFT_MOTORS)
                                           : (ESC_PWM_LEFT_MOTORS  > ESC_PWM_RIGHT_MOTORS);
    const bool bounded        = abs_i32(final_angle) < 100 &&
                                (FLIGHT_STATUS_REG & STATUS_FAILSAFE_BIT) == 0U;
    return direction_ok && mixer_ok && bounded;
}

static bool selftest_failsafe_latch(void) {
    PID_Controller_t pid = { 0, 0 };
    reset_sim_state();
    if (!flight_arm_request(&pid)) return false;

    IMU_ROLL_ANGLE_DEG10 = FAILSAFE_DEG10 + 1;
    flight_control_loop_step(&pid);

    const bool latched = (FLIGHT_STATUS_REG & STATUS_FAILSAFE_BIT) != 0U &&
                         (FLIGHT_STATUS_REG & STATUS_ARMED_BIT)    == 0U &&
                         ESC_PWM_LEFT_MOTORS == PWM_MIN_IDLE &&
                         ESC_PWM_RIGHT_MOTORS == PWM_MIN_IDLE;

    IMU_ROLL_ANGLE_DEG10 = 0;                       /* level again ...          */
    const bool rearm_refused = !flight_arm_request(&pid);  /* ... still refused */

    flight_clear_failsafe();
    const bool rearm_after_reset = flight_arm_request(&pid);
    return latched && rearm_refused && rearm_after_reset;
}

static int run_selftests(void) {
    int failures = 0;
    struct { const char *name; bool ok; } r[] = {
        { "positive wind (right-side down) corrected", selftest_wind_case( 300.0f, +1) },
        { "negative wind (left-side down) corrected",  selftest_wind_case(-300.0f, -1) },
        { "failsafe latches and blocks re-arm",        selftest_failsafe_latch()       },
    };
    for (size_t i = 0; i < sizeof r / sizeof r[0]; i++) {
        printf("[%s] %s\n", r[i].ok ? "PASS" : "FAIL", r[i].name);
        if (!r[i].ok) failures++;
    }
    return failures == 0 ? 0 : 1;
}

int main(int argc, char **argv) {
    if (argc > 1 && strcmp(argv[1], "--test") == 0) return run_selftests();

    PID_Controller_t roll_pid = { .integral_error = 0, .target_angle_deg10 = 0 };
    Airframe_t frame = { 0.0f, 0.0f };

    printf("=== Drone roll stabilizer (250 Hz) ===\n");
    printf("Arm request: %s\n\n", flight_arm_request(&roll_pid) ? "accepted" : "REFUSED");

    for (unsigned t = 0; t < 400; t++) {
        const char *event = "";
        float wind = wind_profile(t, &event);

        airframe_step(&frame, wind);          /* physics + sensors */
        flight_control_loop_step(&roll_pid);  /* firmware          */

        if (t % 10 == 0) print_telemetry(t, event);
    }

    printf("\nRe-arm attempt after failsafe: %s\n",
           flight_arm_request(&roll_pid) ? "accepted (BUG)" : "refused (correct)");
    return 0;
}