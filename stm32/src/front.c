/* N2 (steering): STEER and FORCE_TX */
#include <limits.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/pwm.h>
#include "zone.h"

#define USER DT_PATH(zephyr_user)

static const struct pwm_dt_spec servo = PWM_DT_SPEC_GET(USER);
static const struct adc_dt_spec isns = ADC_DT_SPEC_GET_BY_NAME(USER, isns_servo);

static K_SEM_DEFINE(ctrl_sem, 0, 1);
static K_MUTEX_DEFINE(ctrl_lock);
static struct ctrl latest;

void actuator_ctrl(const struct ctrl *c)
{
	k_mutex_lock(&ctrl_lock, K_FOREVER);
	latest = *c;
	k_mutex_unlock(&ctrl_lock);
	k_sem_give(&ctrl_sem);
}

void actuator_error(void)
{
	/* steering keeps following the wheel in the error state, unless this zone's
	 * own test button failed it (STEER holds the servo then) */
}

/* STEER: -450..450 deg -> 1..2 ms servo pulse */
static void steer_task(void *p1, void *p2, void *p3)
{
	while (1) {
		k_sem_take(&ctrl_sem, K_FOREVER);
		if (monitor_self_test()) {
			continue; /* this zone failed itself: hold the servo (R3) */
		}
		k_mutex_lock(&ctrl_lock, K_FOREVER);
		int steer = latest.steer;
		k_mutex_unlock(&ctrl_lock);

		pwm_set_pulse_dt(&servo, PWM_USEC(1500 + steer * 500 / STEER_MAX));
	}
}

/* servo current in mA: 50 mOhm shunt into an INA180A1 (gain 20) is 1 V per A, so 1 mV = 1 mA */
static int servo_ma(void)
{
	int16_t raw;
	struct adc_sequence seq = { .buffer = &raw, .buffer_size = sizeof(raw) };
	int32_t mv;

	adc_sequence_init_dt(&isns, &seq);
	if (adc_read_dt(&isns, &seq)) {
		return 0;
	}
	mv = raw;
	adc_raw_to_millivolts_dt(&isns, &mv);
	return mv;
}

/*
 * FORCE_TX: samples the servo current every 5 ms and sends the average every 50 ms.
 * The board's RC filter (1k / 0.47 uF, ~340 Hz) takes out the servo's own PWM; the
 * 10-sample average smooths what is left across its 20 ms frames.
 * Force = load above the idle current found at power-up, scaled so FORCE_FULL_MA
 * reads 100, pushing back toward centre (opposite to the steering direction).
 */
static void force_task(void *p1, void *p2, void *p3)
{
	static atomic_t seq;
	int64_t next = k_uptime_get();
	int idle_ma = INT_MAX, windows = 0, sum = 0, n = 0;

	while (1) {
		next += FORCE_SAMPLE_MS;
		k_sleep(K_TIMEOUT_ABS_MS(next));
		sum += servo_ma();
		if (++n < FORCE_PERIOD_MS / FORCE_SAMPLE_MS) {
			continue;
		}
		int avg = sum / n;

		sum = n = 0;
		if (windows < FORCE_IDLE_WINDOWS) {
			/* first 200 ms after power-up, servo centred: the quietest window is the idle draw */
			idle_ma = MIN(idle_ma, avg);
			windows++;
		}

		k_mutex_lock(&ctrl_lock, K_FOREVER);
		int steer = latest.steer;
		k_mutex_unlock(&ctrl_lock);

		int mag = CLAMP((avg - idle_ma) * 100 / FORCE_FULL_MA, 0, 100);
		int dir = steer > 0 ? -1 : steer < 0 ? 1 : 0;
		uint8_t d[MSG_DLC] = { 0, (uint8_t)(int8_t)(FORCE_SIGN * dir * mag) };

		send_both(ID_FORCE, &seq, d);
	}
}

K_THREAD_DEFINE(steer_tid, 1024, steer_task, NULL, NULL, NULL, PRIO_ACT, 0, SYS_FOREVER_MS);
K_THREAD_DEFINE(force_tid, 1024, force_task, NULL, NULL, NULL, PRIO_FORCE, 0, SYS_FOREVER_MS);

int actuator_init(void)
{
	if (!pwm_is_ready_dt(&servo) || pwm_set_pulse_dt(&servo, PWM_USEC(1500)) ||
	    !adc_is_ready_dt(&isns) || adc_channel_setup_dt(&isns)) {
		return -ENODEV;
	}
	k_thread_start(steer_tid);
	k_thread_start(force_tid); /* first send is 50 ms out, after CAN is started */
	return 0;
}
