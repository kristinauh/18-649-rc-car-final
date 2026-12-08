/* N3 (drivetrain): DRIVE and PID, both rear motors through the L298 */
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include "zone.h"

#define USER DT_PATH(zephyr_user)

/* index 0 = left motor (ENA, IN1/IN2), 1 = right motor (ENB, IN3/IN4) */
static const struct pwm_dt_spec en[2] = {
	PWM_DT_SPEC_GET_BY_NAME(USER, left),
	PWM_DT_SPEC_GET_BY_NAME(USER, right),
};
static const struct gpio_dt_spec in_a[2] = {
	GPIO_DT_SPEC_GET(USER, in1_gpios),
	GPIO_DT_SPEC_GET(USER, in3_gpios),
};
static const struct gpio_dt_spec in_b[2] = {
	GPIO_DT_SPEC_GET(USER, in2_gpios),
	GPIO_DT_SPEC_GET(USER, in4_gpios),
};
static const struct gpio_dt_spec pwm_set_pin = GPIO_DT_SPEC_GET(USER, pwm_set_gpios);
static const struct gpio_dt_spec brake_light = GPIO_DT_SPEC_GET(USER, brake_light_gpios);

static K_SEM_DEFINE(ctrl_sem, 0, 1);
static K_MUTEX_DEFINE(ctrl_lock);
static struct ctrl latest;
static uint8_t duty_pct; /* setpoint DRIVE hands to PID */
static bool braking = true; /* power up braked: zones start in error */

void actuator_ctrl(const struct ctrl *c)
{
	k_mutex_lock(&ctrl_lock, K_FOREVER);
	latest = *c;
	k_mutex_unlock(&ctrl_lock);
	k_sem_give(&ctrl_sem);
}

/* entering error: wake DRIVE so the motor brakes now, not on the next CTRL */
void actuator_error(void)
{
	k_sem_give(&ctrl_sem);
}

/*
 * L298 per motor: IN_A high / IN_B low = forward at the EN duty cycle.
 * Braking ties both motor leads together (IN_A = IN_B) with EN fully on,
 * which is the L298's fast motor stop (dynamic braking).
 * If a wheel spins backwards, swap that motor's two IN pins in rear.overlay.
 */
static void set_drive(uint8_t pct, bool brake)
{
	for (int m = 0; m < 2; m++) {
		gpio_pin_set_dt(&in_a[m], !brake);
		gpio_pin_set_dt(&in_b[m], 0);
		pwm_set_pulse_dt(&en[m], brake ? en[m].period : en[m].period / 100 * pct);
	}
	gpio_pin_set_dt(&brake_light, brake);
}

/* DRIVE: brake in error or on brake pedal, otherwise throttle */
static void drive_task(void *p1, void *p2, void *p3)
{
	while (1) {
		k_sem_take(&ctrl_sem, K_FOREVER);
		k_mutex_lock(&ctrl_lock, K_FOREVER);
		bool brake = monitor_in_error() || latest.brake > 0;
		uint8_t duty = brake ? 0 : latest.throttle;
		duty_pct = duty;
		braking = brake;
		k_mutex_unlock(&ctrl_lock);

		set_drive(duty, brake);
		gpio_pin_toggle_dt(&pwm_set_pin);
	}
}

/* PID: 10 ms. Only holds the setpoint for now; the encoder speed loop goes
 * here (encoders: right PA0/PA1, left PB4/PB5, see rear.overlay). */
static void pid_task(void *p1, void *p2, void *p3)
{
	int64_t next = k_uptime_get();

	while (1) {
		k_mutex_lock(&ctrl_lock, K_FOREVER);
		uint8_t duty = duty_pct;
		bool brake = braking;
		k_mutex_unlock(&ctrl_lock);

		set_drive(duty, brake);
		next += PID_PERIOD_MS;
		k_sleep(K_TIMEOUT_ABS_MS(next));
	}
}

K_THREAD_DEFINE(drive_tid, 1024, drive_task, NULL, NULL, NULL, PRIO_ACT, 0, SYS_FOREVER_MS);
K_THREAD_DEFINE(pid_tid, 1024, pid_task, NULL, NULL, NULL, PRIO_PID, 0, SYS_FOREVER_MS);

int actuator_init(void)
{
	for (int m = 0; m < 2; m++) {
		if (!pwm_is_ready_dt(&en[m]) || !gpio_is_ready_dt(&in_a[m]) ||
		    gpio_pin_configure_dt(&in_a[m], GPIO_OUTPUT_INACTIVE) ||
		    gpio_pin_configure_dt(&in_b[m], GPIO_OUTPUT_INACTIVE)) {
			return -ENODEV;
		}
	}
	if (gpio_pin_configure_dt(&pwm_set_pin, GPIO_OUTPUT_INACTIVE) ||
	    gpio_pin_configure_dt(&brake_light, GPIO_OUTPUT_INACTIVE)) {
		return -ENODEV;
	}
	set_drive(0, true); /* power up braked: zones start in error */
	k_thread_start(drive_tid);
	k_thread_start(pid_tid);
	return 0;
}