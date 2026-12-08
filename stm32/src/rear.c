/*
 * N3 (drivetrain): DRIVE and PID, both rear motors through the L298.
 * PID also watches the encoders (stuck wheel), the ACS712s (open / overloaded
 * motor) and the battery (low-voltage cutoff).
 */
#include <stdint.h>
#include <stdlib.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include "zone.h"

#define USER DT_PATH(zephyr_user)

/* index 0 = left motor (ENA, IN1/IN2, encoder J2), 1 = right motor (ENB, IN3/IN4, encoder J3) */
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
static const struct gpio_dt_spec enc[2] = {
	GPIO_DT_SPEC_GET(USER, enc_l_gpios),
	GPIO_DT_SPEC_GET(USER, enc_r_gpios),
};
static const struct adc_dt_spec isns[2] = {
	ADC_DT_SPEC_GET_BY_NAME(USER, isns_l),
	ADC_DT_SPEC_GET_BY_NAME(USER, isns_r),
};
static const struct adc_dt_spec vbat = ADC_DT_SPEC_GET_BY_NAME(USER, vbat);
static const struct gpio_dt_spec pwm_set_pin = GPIO_DT_SPEC_GET(USER, pwm_set_gpios);
static const struct gpio_dt_spec brake_light = GPIO_DT_SPEC_GET(USER, brake_light_gpios);
static const struct gpio_dt_spec overload_pin = GPIO_DT_SPEC_GET(USER, overload_gpios);

static K_SEM_DEFINE(ctrl_sem, 0, 1);
static K_MUTEX_DEFINE(ctrl_lock);
static struct ctrl latest;
static uint8_t throttle_pct; /* setpoint DRIVE hands to PID */
static bool braking = true;  /* power up braked: zones start in error */
static int trim_pct;         /* PID's correction on top of the throttle feed-forward */

static atomic_t edges[2]; /* encoder edges since PID last looked */
static struct gpio_callback enc_cb[2];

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

static int clamp_int(int v, int lo, int hi)
{
	return v < lo ? lo : v > hi ? hi : v;
}

/*
 * L298 per motor: IN_A high / IN_B low = forward at the EN duty cycle.
 * Braking ties both motor leads together (IN_A = IN_B) with EN fully on,
 * which is the L298's fast motor stop (dynamic braking).
 * If a wheel spins backwards, swap that motor's two IN pins in rear.overlay.
 */
static void set_drive(int pct, bool brake)
{
	for (int m = 0; m < 2; m++) {
		gpio_pin_set_dt(&in_a[m], !brake);
		gpio_pin_set_dt(&in_b[m], 0);
		pwm_set_pulse_dt(&en[m], brake ? en[m].period : en[m].period / 100 * pct);
	}
	gpio_pin_set_dt(&brake_light, brake);
}

/* DRIVE: brake in error or on brake pedal, otherwise throttle plus the PID trim (R2.1/R2.2) */
static void drive_task(void *p1, void *p2, void *p3)
{
	while (1) {
		k_sem_take(&ctrl_sem, K_FOREVER);
		k_mutex_lock(&ctrl_lock, K_FOREVER);
		bool brake = monitor_in_error() || latest.brake > 0;

		throttle_pct = brake ? 0 : latest.throttle;
		braking = brake;
		int duty = throttle_pct ? clamp_int(throttle_pct + trim_pct, 0, DUTY_MAX_PCT) : 0;
		k_mutex_unlock(&ctrl_lock);

		set_drive(duty, brake);
		gpio_pin_toggle_dt(&pwm_set_pin);
	}
}

static void enc_isr(const struct device *dev, struct gpio_callback *cb, uint32_t pins)
{
	ARG_UNUSED(dev);
	atomic_inc(&edges[cb == &enc_cb[0] ? 0 : 1]);
	ARG_UNUSED(pins);
}

static int read_mv(const struct adc_dt_spec *ch)
{
	int16_t raw;
	struct adc_sequence seq = { .buffer = &raw, .buffer_size = sizeof(raw) };
	int32_t mv;

	adc_sequence_init_dt(ch, &seq);
	if (adc_read_dt(ch, &seq)) {
		return -1;
	}
	mv = raw;
	adc_raw_to_millivolts_dt(ch, &mv);
	return mv;
}

/* ACS712 zero, measured at power-up while both motors are braked */
static int isns_zero_mv[2];

static int motor_ma(int m)
{
	return (read_mv(&isns[m]) - isns_zero_mv[m]) * 1000 / ISNS_MV_PER_A;
}

/*
 * PID: 10 ms. Target speed = throttle * ENC_MAX_EPS / 100 (edges per second, the
 * average of both wheels). Throttle is fed forward as duty; a PI term trims it.
 * Also runs the stuck-wheel boost, the motor current checks and the battery cutoff.
 */
static void pid_task(void *p1, void *p2, void *p3)
{
	/* CAN and the monitor start after us: don't report a fault before they're up */
	k_msleep(PID_START_MS);

	int64_t next = k_uptime_get();
	int64_t last_edge_ms = next;
	int integ = 0, boost = 0;
	int over_ticks[2] = { 0 }, open_ticks[2] = { 0 }, low_ticks = 0;
	bool low_batt = false;

	while (1) {
		next += PID_PERIOD_MS;
		k_sleep(K_TIMEOUT_ABS_MS(next));
		int64_t now = k_uptime_get();

		k_mutex_lock(&ctrl_lock, K_FOREVER);
		int thr = throttle_pct;
		bool brake = braking;
		k_mutex_unlock(&ctrl_lock);

		/* speed: average of both wheels, in edges per second */
		int e0 = atomic_set(&edges[0], 0), e1 = atomic_set(&edges[1], 0);
		int eps = (e0 + e1) * 1000 / (2 * PID_PERIOD_MS);

		if (e0 || e1) {
			last_edge_ms = now;
		}

		int duty = 0;

		if (brake || thr == 0) {
			integ = 0;
			boost = 0;
		} else {
			/* error in percent of top speed, so the gains don't depend on the encoder */
			int err = thr - eps * 100 / ENC_MAX_EPS;

			integ = clamp_int(integ + err, -INTEG_MAX, INTEG_MAX);
			int trim = err * KP_X10 / 10 + integ * KI_X100 / 100;

			/* stuck wheel: commanded to move, no encoder edges for 200 ms: ramp duty up */
			if (now - last_edge_ms >= STUCK_MS) {
				boost = MIN(boost + STUCK_STEP_PCT, STUCK_MAX_PCT);
			} else {
				boost = 0;
			}
			duty = clamp_int(thr + trim, 0, DUTY_MAX_PCT);
			if (boost) {
				duty = MAX(duty, MIN(thr + boost, STUCK_MAX_PCT));
			}

			k_mutex_lock(&ctrl_lock, K_FOREVER);
			trim_pct = trim;
			k_mutex_unlock(&ctrl_lock);
		}
		set_drive(duty, brake);

		/* motor current: overload trips fast, open motor needs a sustained drive with no current */
		bool overload = false;

		for (int m = 0; m < 2; m++) {
			int ma = abs(motor_ma(m));

			over_ticks[m] = ma > OVERLOAD_MA ? over_ticks[m] + 1 : 0;
			open_ticks[m] = (!brake && duty >= OPEN_CHECK_DUTY_PCT && ma < OPEN_MA) ?
						open_ticks[m] + 1 : 0;
			if (over_ticks[m] >= OVERLOAD_TICKS) {
				overload = true;
			}
			if (over_ticks[m] >= OVERLOAD_TICKS || open_ticks[m] >= OPEN_TICKS) {
				/* say which motor, which check, at what duty and current */
				int kind = over_ticks[m] >= OVERLOAD_TICKS ? MOTOR_FAULT_OVERLOAD
									     : MOTOR_FAULT_OPEN;
				int16_t sma = (int16_t)CLAMP(motor_ma(m), INT16_MIN, INT16_MAX);
				uint8_t info[4] = { (uint8_t)(m | kind << 4), (uint8_t)duty,
						    (uint8_t)sma, (uint8_t)(sma >> 8) };

				monitor_fault_info(FAULT_MOTOR, info);
			}
		}
		gpio_pin_set_dt(&overload_pin, overload);

		/* battery: VBAT_SENSE is VBAT / 4; latch below 9 V, release above 9.5 V */
		int vbat_mv = read_mv(&vbat) * VBAT_DIVIDER;

		low_ticks = vbat_mv >= 0 && vbat_mv < VBAT_CUTOFF_MV ? low_ticks + 1 : 0;
		if (low_ticks >= VBAT_TICKS) {
			low_batt = true;
		} else if (vbat_mv > VBAT_RESUME_MV) {
			low_batt = false;
		}
		if (low_batt) {
			monitor_fault(FAULT_LOW_BATT);
		}
	}
}

K_THREAD_DEFINE(drive_tid, 1024, drive_task, NULL, NULL, NULL, PRIO_ACT, 0, SYS_FOREVER_MS);
K_THREAD_DEFINE(pid_tid, 1024, pid_task, NULL, NULL, NULL, PRIO_PID, 0, SYS_FOREVER_MS);

int actuator_init(void)
{
	for (int m = 0; m < 2; m++) {
		if (!pwm_is_ready_dt(&en[m]) || !gpio_is_ready_dt(&in_a[m]) ||
		    gpio_pin_configure_dt(&in_a[m], GPIO_OUTPUT_INACTIVE) ||
		    gpio_pin_configure_dt(&in_b[m], GPIO_OUTPUT_INACTIVE) ||
		    gpio_pin_configure_dt(&enc[m], GPIO_INPUT) ||
		    !adc_is_ready_dt(&isns[m]) || adc_channel_setup_dt(&isns[m])) {
			return -ENODEV;
		}
		/* one encoder channel per wheel, both edges: PB5 shares EXTI line 5 with the test button */
		gpio_init_callback(&enc_cb[m], enc_isr, BIT(enc[m].pin));
		gpio_add_callback(enc[m].port, &enc_cb[m]);
		gpio_pin_interrupt_configure_dt(&enc[m], GPIO_INT_EDGE_BOTH);
	}
	if (adc_channel_setup_dt(&vbat) ||
	    gpio_pin_configure_dt(&pwm_set_pin, GPIO_OUTPUT_INACTIVE) ||
	    gpio_pin_configure_dt(&brake_light, GPIO_OUTPUT_INACTIVE) ||
	    gpio_pin_configure_dt(&overload_pin, GPIO_OUTPUT_INACTIVE)) {
		return -ENODEV;
	}
	set_drive(0, true); /* power up braked: zones start in error */

	/* motors are braked and still: whatever the ACS712s read now is their zero */
	for (int m = 0; m < 2; m++) {
		int sum = 0;

		for (int i = 0; i < 32; i++) {
			sum += read_mv(&isns[m]);
		}
		isns_zero_mv[m] = sum / 32;
	}

	k_thread_start(drive_tid);
	k_thread_start(pid_tid);
	return 0;
}
