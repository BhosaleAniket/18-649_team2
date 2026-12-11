/*
 * node3.c - N3 rear / drivetrain zone: DRIVE and PID
 *
 * Outputs are test points this lab (scoped, not wired to the H-bridge):
 *   PWM_OUT  PA8  TIM1_CH1 20 kHz motor PWM (L298N EN)
 *   DIR_A    PC0  1 = drive forward (IN1=1, IN2=0); 0 = brake (IN1=IN2,
 *                 EN held at 100%, the L298N fast stop from Lab 2)
 *   Reverse (CTRL buttons bit3): on a change of gear DRIVE brakes for
 *   GEAR_CHANGE_BRAKE_MS, then drives the other way, capped at
 *   REVERSE_MAX_DUTY. On the PCB, reverse = IN1/IN3 high.
 *   PWM_SET  PA12 toggles right after every duty write
 *
 * DRIVE (prio 2): woken by every valid CTRL. Brake has priority: brake
 *   pressed -> DIR_A low and PWM 100% immediately (this is the edge the
 *   brake chain is measured to). Otherwise DIR_A high, a feed-forward duty
 *   from the throttle is written at once, and the target goes to PID.
 * PID (prio 6, 10 ms): PI speed loop. No encoders in this lab, so the
 *   measured speed comes from a first-order motor model; the task, its
 *   period and its WCET are the template's, the plant is simulated.
 */

#include <zephyr/kernel.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/spinlock.h>

#include "catalog.h"
#include "config.h"
#include "node.h"
#include "state.h"
#include "wcet.h"

static const struct device *const motor = DEVICE_DT_GET(DT_NODELABEL(motor_pwm));
static const struct gpio_dt_spec tp_dir = GPIO_DT_SPEC_GET(DT_NODELABEL(tp_dir_a), gpios);
static const struct gpio_dt_spec tp_pwm_set = GPIO_DT_SPEC_GET(DT_NODELABEL(tp_pwm_set), gpios);

#define MOTOR_CHANNEL   1           /* TIM1_CH1 */

/* PCB build: both L298N channels, ENB (TIM1_CH2) gets ENA's duty.
 * On the bench (2026-12-09) both motors ran backwards with IN1/IN3 high,
 * so on the PCB forward is IN2 and IN4 high, IN1 and IN3 low. Brake is
 * unchanged: all four inputs low with EN at 100 % (L298N fast stop). */
#if DT_NODE_EXISTS(DT_NODELABEL(motor_in3))
#define HAVE_SECOND_MOTOR 1
#define MOTOR2_CHANNEL  2           /* TIM1_CH2, ENB */
static const struct gpio_dt_spec motor_in2 = GPIO_DT_SPEC_GET(DT_NODELABEL(motor_in2), gpios);
static const struct gpio_dt_spec motor_in3 = GPIO_DT_SPEC_GET(DT_NODELABEL(motor_in3), gpios);
static const struct gpio_dt_spec motor_in4 = GPIO_DT_SPEC_GET(DT_NODELABEL(motor_in4), gpios);
#endif

enum drive_mode { DRIVE_BRAKE = 0, DRIVE_FORWARD = 1, DRIVE_REVERSE = 2 };

static void set_drive(enum drive_mode m)
{
#ifdef HAVE_SECOND_MOTOR
    /* Lower all four inputs first, so no pair is ever driven both ways
     * at once; all low with EN at 100 % is the brake. On the PCB forward
     * is IN2/IN4 high and reverse is IN1/IN3 high. */
    gpio_pin_set_dt(&tp_dir, 0);                /* IN1 */
    gpio_pin_set_dt(&motor_in3, 0);             /* IN3 */
    gpio_pin_set_dt(&motor_in2, 0);             /* IN2 */
    gpio_pin_set_dt(&motor_in4, 0);             /* IN4 */
    if (m == DRIVE_FORWARD) {
        gpio_pin_set_dt(&motor_in2, 1);
        gpio_pin_set_dt(&motor_in4, 1);
    } else if (m == DRIVE_REVERSE) {
        gpio_pin_set_dt(&tp_dir, 1);
        gpio_pin_set_dt(&motor_in3, 1);
    }
#else
    /* Nucleo bench: only DIR_A (IN1) exists, no H-bridge. Reverse shows as
     * forward on the test point. */
    gpio_pin_set_dt(&tp_dir, m != DRIVE_BRAKE);
#endif
}

/* PI gains (Lab 2 values) and the simulated plant */
#define KP              0.010f
#define KI              0.050f
#define MAX_RPM         200.0f      /* full throttle target */
#define PLANT_TAU_S     0.15f       /* motor time constant, model only */

K_MUTEX_DEFINE(act_lock);           /* DRIVE, PID and fail-safe all write the bridge */

static bool braking = true;         /* protected by act_lock */
static bool reverse_gear;           /* protected by act_lock: gear being driven */
static uint32_t gear_hold_until_ms; /* protected by act_lock: brake until then */
static float target_rpm;            /* protected by act_lock */
static float sim_rpm, integ;        /* PID only */

static float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static void write_duty(float duty)
{
    duty = clampf(duty, 0.0f, 1.0f);
    uint32_t pulse = (uint32_t)(duty * (float)MOTOR_PERIOD_NS);
    pwm_set(motor, MOTOR_CHANNEL, MOTOR_PERIOD_NS, pulse, PWM_POLARITY_NORMAL);
#ifdef HAVE_SECOND_MOTOR
    pwm_set(motor, MOTOR2_CHANNEL, MOTOR_PERIOD_NS, pulse, PWM_POLARITY_NORMAL);
#endif
    gpio_pin_toggle_dt(&tp_pwm_set);            /* PWM_SET */
}

/* Caller holds act_lock */
static void brake_now(void)
{
    set_drive(DRIVE_BRAKE);                     /* brake: the measured edge */
    write_duty(1.0f);
    braking = true;
    target_rpm = 0.0f;
}

void node_apply_fail_safe(void)
{
    k_mutex_lock(&act_lock, K_FOREVER);
    brake_now();
    k_mutex_unlock(&act_lock);
}

/* ------------------------------------------------------------------ */
/* DRIVE                                                              */
/* ------------------------------------------------------------------ */

K_SEM_DEFINE(ctrl_sem, 0, 1);

void node_on_ctrl(void)
{
    k_sem_give(&ctrl_sem);
}

K_THREAD_STACK_DEFINE(drive_stack, STACK_MEDIUM);
static struct k_thread drive_thread;

static void drive_fn(void *a, void *b, void *c)
{
    ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);

    while (1) {
        k_sem_take(&ctrl_sem, K_FOREVER);
        WCET_BEGIN(drive);
        struct ctrl_cmd cmd;
        state_get_ctrl(&cmd);

        bool want_rev = cmd.valid && (cmd.buttons & CTRL_BTN_REVERSE) != 0;
        uint32_t now = k_uptime_get_32();
        bool gear_changed = false;

        k_mutex_lock(&act_lock, K_FOREVER);
        WCET_BEGIN(cs);
        if (want_rev != reverse_gear) {
            /* Gear change: never reverse a turning motor. Brake for
             * GEAR_CHANGE_BRAKE_MS first, then drive the new way. */
            reverse_gear = want_rev;
            gear_hold_until_ms = now + GEAR_CHANGE_BRAKE_MS;
            gear_changed = true;
        }
        if (state_in_error() || !cmd.valid || cmd.brk > BRAKE_ON_THRESHOLD ||
            (int32_t)(now - gear_hold_until_ms) < 0) {
            brake_now();                        /* brake first */
        } else {
            float thr = cmd.thr / 255.0f;
            float max_duty = reverse_gear ? REVERSE_MAX_DUTY : MAX_DUTY;
            if (braking) {
                integ = 0.0f;                   /* clean start after a brake */
            }
            braking = false;
            /* PID scales speed to MAX_DUTY; in reverse the target is scaled
             * down so its duty stays near REVERSE_MAX_DUTY. */
            target_rpm = thr * MAX_RPM * (max_duty / MAX_DUTY);
            set_drive(reverse_gear ? DRIVE_REVERSE : DRIVE_FORWARD);
            write_duty(thr * max_duty);         /* feed-forward now; PID trims */
        }
        WCET_END(W_ACT_CS, cs);
        k_mutex_unlock(&act_lock);
        WCET_END(W_DRIVE, drive);
        if (gear_changed) {                     /* printk is slow: outside the lock and the timing */
            printk("DRIVE: %s, braking %d ms before driving\n", want_rev ? "reverse" : "forward",
                   GEAR_CHANGE_BRAKE_MS);
        }
    }
}

/* ------------------------------------------------------------------ */
/* PID                                                                */
/* ------------------------------------------------------------------ */

K_TIMER_DEFINE(pid_timer, NULL, NULL);
K_THREAD_STACK_DEFINE(pid_stack, STACK_MEDIUM);
static struct k_thread pid_thread;

static void pid_fn(void *a, void *b, void *c)
{
    ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);
    const float dt = PID_PERIOD_MS / 1000.0f;
    float duty = 0.0f;

    k_timer_start(&pid_timer, K_MSEC(PID_PERIOD_MS), K_MSEC(PID_PERIOD_MS));
    while (1) {
        k_timer_status_sync(&pid_timer);
        WCET_BEGIN(pid);

        /* Snapshot under the lock, compute outside it, write under it, so
         * DRIVE is never blocked for the length of the PI computation. */
        k_mutex_lock(&act_lock, K_FOREVER);
        bool brk_now = braking;
        float target = target_rpm;
        k_mutex_unlock(&act_lock);

        if (brk_now) {
            duty = 0.0f;
            integ = 0.0f;
        } else {
            float err = target - sim_rpm;
            float ff = (target / MAX_RPM) * MAX_DUTY;
            float unclamped = ff + KP * err + KI * (integ + err * dt);
            if (unclamped > 0.0f && unclamped < MAX_DUTY) {
                integ += err * dt;              /* anti-windup: integrate only when not saturated */
            }
            duty = clampf(ff + KP * err + KI * integ, 0.0f, MAX_DUTY);

            k_mutex_lock(&act_lock, K_FOREVER);
            if (!braking) {                     /* DRIVE may have braked meanwhile */
                if (reverse_gear && duty > REVERSE_MAX_DUTY) {
                    duty = REVERSE_MAX_DUTY;    /* reverse speed cap */
                }
                write_duty(duty);
            }
            k_mutex_unlock(&act_lock);
        }

        /* Simulated motor: first-order response to the applied duty */
        float applied_rpm = braking ? 0.0f : (duty / MAX_DUTY) * MAX_RPM;
        sim_rpm += (applied_rpm - sim_rpm) * (dt / PLANT_TAU_S);

        WCET_END(W_PID, pid);
        wdt_checkin(WDT_BIT_NODE);
    }
}

/* ------------------------------------------------------------------ */

int node_init(void)
{
    if (!device_is_ready(motor) || !gpio_is_ready_dt(&tp_dir) || !gpio_is_ready_dt(&tp_pwm_set)) {
        return -ENODEV;
    }
    gpio_pin_configure_dt(&tp_dir, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&tp_pwm_set, GPIO_OUTPUT_INACTIVE);
#ifdef HAVE_SECOND_MOTOR
    if (!gpio_is_ready_dt(&motor_in2) || !gpio_is_ready_dt(&motor_in3) || !gpio_is_ready_dt(&motor_in4)) {
        return -ENODEV;
    }
    gpio_pin_configure_dt(&motor_in2, GPIO_OUTPUT_INACTIVE);   /* IN2 low */
    gpio_pin_configure_dt(&motor_in3, GPIO_OUTPUT_INACTIVE);
    gpio_pin_configure_dt(&motor_in4, GPIO_OUTPUT_INACTIVE);   /* IN4 low */
#endif
    node_apply_fail_safe();                     /* power-up = error = braked */

    k_thread_create(&drive_thread, drive_stack, K_THREAD_STACK_SIZEOF(drive_stack),
                    drive_fn, NULL, NULL, NULL, PRIO_ACTUATE, 0, K_NO_WAIT);
    k_thread_name_set(&drive_thread, "drive");
    k_thread_create(&pid_thread, pid_stack, K_THREAD_STACK_SIZEOF(pid_stack),
                    pid_fn, NULL, NULL, NULL, PRIO_PID, 0, K_NO_WAIT);
    k_thread_name_set(&pid_thread, "pid");
    return 0;
}
