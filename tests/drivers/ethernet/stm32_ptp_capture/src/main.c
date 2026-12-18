/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <soc.h>
#include <stm32_ll_tim.h>
#include <zephyr/device.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/pm/policy.h>
#include <zephyr/precision_timing/precision_clock_capture.h>
#include <zephyr/precision_timing/precision_clock_output.h>
#include <zephyr/precision_timing/precision_clock_ptp.h>
#include <zephyr/ztest.h>

#define MAC_IRQ DT_IRQN(DT_NODELABEL(mac))
#define FIFO_DEPTH 4U
#define EVENT_TIMEOUT K_MSEC(100)

struct capture_log {
	struct precision_clock_capture_sample samples[FIFO_DEPTH];
	volatile uint32_t calls;
	volatile uint32_t completed;
	bool bad_context;
	bool retrigger;
};

static struct precision_clock_ptp_adapter adapter;
static const struct precision_clock *phc;
static bool capture_owned;
static bool output_owned;
static bool mac_masked;
static struct capture_log events;
static struct capture_log restarted;
static K_SEM_DEFINE(delivered, 0, FIFO_DEPTH);

static void record_edge(uint32_t channel, const struct precision_clock_capture_sample *sample,
			void *user_data)
{
	struct capture_log *log = user_data;
	uint32_t index = log->calls++;

	if (!k_is_in_isr() || channel != 0U) {
		log->bad_context = true;
	}
	if (index < ARRAY_SIZE(log->samples)) {
		log->samples[index] = *sample;
	}
	if (index == 0U && log->retrigger) {
		LL_TIM_EnableCounter(TIM2);
	}
	/* Wake the stopping thread before the final access to its context. */
	k_sem_give(&delivered);
	log->completed = index + 1U;
}

static void start_capture(struct capture_log *log, uint32_t mode)
{
	const struct precision_clock_capture_config config = {
		.flags = PRECISION_CLOCK_CAPTURE_RISING_EDGE | mode,
		.callback = record_edge,
		.user_data = log,
	};

	*log = (struct capture_log){0};
	k_sem_reset(&delivered);
	zassert_ok(precision_clock_capture_start(phc, 0, &config));
	capture_owned = true;
}

static int stop_capture(void)
{
	int ret = precision_clock_capture_stop(phc, 0);

	capture_owned = ret != 0;
	return ret;
}

static int stop_output(void)
{
	int ret = precision_clock_output_stop(phc, 0);

	output_owned = ret != 0;
	return ret;
}

static void mask_mac(void)
{
	irq_disable(MAC_IRQ);
	mac_masked = true;
}

static void restore_mac(void)
{
	if (mac_masked) {
		irq_enable(MAC_IRQ);
		mac_masked = false;
	}
}

/* Leave PA0 undriven. CEN drives TRGO until one-pulse mode clears it after 1 us. */
static void pulse(void)
{
	LL_TIM_EnableCounter(TIM2);
	k_busy_wait(5U);
}

static void queue_pulses(unsigned int count)
{
	mask_mac();
	for (unsigned int i = 0; i < count; ++i) {
		pulse();
	}
	restore_mac();
}

static void expect_edges(const struct capture_log *log, unsigned int count)
{
	k_timepoint_t deadline = sys_timepoint_calc(EVENT_TIMEOUT);

	for (unsigned int i = 0; i < count; ++i) {
		zassert_ok(k_sem_take(&delivered, sys_timepoint_timeout(deadline)));
		zassert_equal(log->samples[i].sequence, i + 1U);
	}
	zassert_false(log->bad_context);
	zassert_equal(log->calls, count);
	zassert_equal(log->completed, count);
}

static void expect_clean_restart(void)
{
	struct precision_clock_capture_sample sample;
	precision_time_t before;

	start_capture(&restarted, PRECISION_CLOCK_CAPTURE_CONTINUOUS);
	zassert_equal(k_sem_take(&delivered, K_MSEC(10)), -EAGAIN);
	zassert_equal(precision_clock_capture_get_latest(phc, 0, &sample), -ENODATA);
	zassert_ok(precision_clock_read(phc, &before));
	pulse();
	expect_edges(&restarted, 1);
	zassert_true(restarted.samples[0].timestamp_ns >= before);
	zassert_equal(restarted.samples[0].lost_count, 0U);
	zassert_equal(events.calls, 1U);
	zassert_equal(events.completed, 1U);
}

ZTEST(stm32_ptp_capture, test_capabilities)
{
	const uint32_t flags = PRECISION_CLOCK_CAPTURE_RISING_EDGE |
			       PRECISION_CLOCK_CAPTURE_FALLING_EDGE |
			       PRECISION_CLOCK_CAPTURE_CONTINUOUS |
			       PRECISION_CLOCK_CAPTURE_SINGLE_SHOT |
			       PRECISION_CLOCK_CAPTURE_CAP_ISR |
			       PRECISION_CLOCK_CAPTURE_CAP_LOSS_DETECTION;
	struct precision_clock_capture_caps caps;

	zassert_ok(precision_clock_capture_get_caps(phc, &caps));
	zassert_equal(caps.channel_count, 1U);
	zassert_not_null(caps.channels);
	zassert_equal(caps.channels[0].flags, flags);
	zassert_equal(caps.channels[0].resolution_ns,
		      NSEC_PER_SEC / CONFIG_ETH_STM32_HAL_PTP_CLOCK_SRC_HZ);
}

static void check_capture_across_step(unsigned int expected)
{
	int ret;

	zassert_ok(precision_clock_set(phc, 9900000000LL));
	mask_mac();
	pulse();
	ret = precision_clock_set(phc, 10100000000LL);
	pulse();
	restore_mac();

	zassert_ok(ret);
	expect_edges(&events, expected);
	zassert_between_inclusive(events.samples[0].timestamp_ns, 9900000000LL, 9999999999LL);
}

ZTEST(stm32_ptp_capture, test_latched_across_step)
{
	start_capture(&events, PRECISION_CLOCK_CAPTURE_CONTINUOUS);
	check_capture_across_step(2);
	zassert_between_inclusive(events.samples[1].timestamp_ns, 10100000000LL, 10200000000LL);
	zassert_equal(events.samples[1].lost_count, 0U);
}

ZTEST(stm32_ptp_capture, test_edge_during_callback)
{
	start_capture(&events, PRECISION_CLOCK_CAPTURE_CONTINUOUS);
	events.retrigger = true;
	/* Let the first one-pulse cycle finish before the callback starts the next. */
	queue_pulses(1);
	expect_edges(&events, 2);
	zassert_true(events.samples[1].timestamp_ns > events.samples[0].timestamp_ns);
	zassert_equal(events.samples[1].lost_count, 0U);
	zassert_equal(k_sem_take(&delivered, K_MSEC(10)), -EAGAIN);
}

ZTEST(stm32_ptp_capture, test_fifo_overrun)
{
	struct precision_clock_capture_sample latest;

	start_capture(&events, PRECISION_CLOCK_CAPTURE_CONTINUOUS);
	queue_pulses(FIFO_DEPTH + 1U);
	expect_edges(&events, FIFO_DEPTH);
	for (size_t i = 1; i < FIFO_DEPTH; ++i) {
		zassert_true(events.samples[i].timestamp_ns > events.samples[i - 1].timestamp_ns);
	}
	zassert_ok(precision_clock_capture_get_latest(phc, 0, &latest));
	zassert_equal(latest.sequence, FIFO_DEPTH);
	zassert_equal(latest.timestamp_ns, events.samples[FIFO_DEPTH - 1].timestamp_ns);
	zassert_true(latest.lost_count >= 1U);
}

ZTEST(stm32_ptp_capture, test_single_shot)
{
	struct precision_clock_capture_sample latest;

	start_capture(&events, PRECISION_CLOCK_CAPTURE_SINGLE_SHOT);
	check_capture_across_step(1);
	zassert_ok(precision_clock_capture_get_latest(phc, 0, &latest));
	zassert_equal(latest.sequence, 1U);
	zassert_equal(latest.timestamp_ns, events.samples[0].timestamp_ns);
	zassert_ok(stop_capture());
	expect_clean_restart();
}

#ifdef CONFIG_PM
static bool stop_mode_locked(void)
{
	return pm_policy_state_lock_is_active(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
}

ZTEST(stm32_ptp_capture, test_stop_mode_while_armed)
{
	const struct precision_clock_capture_config config = {
		.flags = PRECISION_CLOCK_CAPTURE_RISING_EDGE | PRECISION_CLOCK_CAPTURE_CONTINUOUS,
	};

	/* Let the console finish transmitting and release its own STOP constraint. */
	zassert_true(WAIT_FOR(!stop_mode_locked(), 10 * USEC_PER_MSEC, k_msleep(1)));
	start_capture(&events, PRECISION_CLOCK_CAPTURE_CONTINUOUS);
	zassert_equal(precision_clock_capture_start(phc, 0, &config), -EBUSY);
	zassert_true(stop_mode_locked());
	zassert_ok(stop_capture());
	zassert_false(stop_mode_locked());

	start_capture(&events, PRECISION_CLOCK_CAPTURE_SINGLE_SHOT);
	zassert_true(stop_mode_locked());
	pulse();
	expect_edges(&events, 1);
	zassert_false(stop_mode_locked());
	zassert_ok(stop_capture());
}
#endif

static void trigger_edge(struct k_timer *timer)
{
	LL_TIM_EnableCounter(TIM2);
}

static K_TIMER_DEFINE(trigger, trigger_edge, NULL);

ZTEST(stm32_ptp_capture, test_stop_barrier)
{
	int ret;
	uint32_t completed;

	start_capture(&events, PRECISION_CLOCK_CAPTURE_CONTINUOUS);
	/* The test thread waits for the ISR, then stops with another edge pending. */
	k_timer_start(&trigger, K_MSEC(10), K_NO_WAIT);
	zassert_ok(k_sem_take(&delivered, EVENT_TIMEOUT));
	mask_mac();
	k_busy_wait(5U);
	pulse();
	ret = stop_capture();
	completed = events.completed;
	restore_mac();

	zassert_ok(ret);
	zassert_equal(completed, 1U);
	zassert_false(events.bad_context);
	zassert_equal(k_sem_take(&delivered, K_MSEC(10)), -EAGAIN);
	expect_clean_restart();
}

ZTEST(stm32_ptp_capture, test_independent_directions)
{
	struct precision_clock_output_config request = {
		.kind = PRECISION_CLOCK_OUTPUT_KIND_WAVEFORM,
		.waveform = {
			.period_ns = NSEC_PER_SEC,
			.width_policy = PRECISION_CLOCK_OUTPUT_WIDTH_EXACT,
			.pulse_width_ns = 200 * NSEC_PER_MSEC,
		},
	};
	struct precision_clock_output_status status;
	precision_time_t now;
	int64_t deadline;
	int ret;

	start_capture(&events, PRECISION_CLOCK_CAPTURE_CONTINUOUS);
	zassert_ok(precision_clock_read(phc, &now));
	zassert_ok(precision_clock_output_next_start_time(now, NSEC_PER_SEC, NSEC_PER_SEC,
							  &request.waveform.first_rising_time));
	ret = precision_clock_output_start(phc, 0, &request);
	output_owned = ret == 0 || ret == -EINPROGRESS;
	zassert_ok(ret);
	pulse();
	expect_edges(&events, 1);
	zassert_ok(stop_capture());
	zassert_ok(precision_clock_output_get_status(phc, 0, &status));
	zassert_true(status.configured);
	zassert_equal(status.config.waveform.first_rising_time, request.waveform.first_rising_time);

	/* Read back the routed PG8 pad, not just the provider's saved configuration. */
	zassert_equal(GPIOG->IDR & BIT(8), 0U);
	/* Only FlexPPS is active during this wait; keep the PHC running independently. */
	pm_policy_state_lock_get(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
	deadline = k_uptime_get() + 2500;
	while ((GPIOG->IDR & BIT(8)) == 0U && k_uptime_get() < deadline) {
		k_msleep(5);
	}
	pm_policy_state_lock_put(PM_STATE_SUSPEND_TO_IDLE, PM_ALL_SUBSTATES);
	zassert_not_equal(GPIOG->IDR & BIT(8), 0U);

	start_capture(&restarted, PRECISION_CLOCK_CAPTURE_CONTINUOUS);
	zassert_ok(stop_output());
	pulse();
	expect_edges(&restarted, 1);
}

static void before(void *fixture)
{
	const struct device *dev = DEVICE_DT_GET(DT_NODELABEL(ptp_clock));

	zassert_false(capture_owned || output_owned);
	zassert_true(device_is_ready(dev));
	zassert_true(irq_is_enabled(MAC_IRQ));
	precision_clock_ptp_init(&adapter, dev);
	phc = precision_clock_ptp_get(&adapter);
}

static void after(void *fixture)
{
	int capture_ret;
	int output_ret;

	k_timer_stop(&trigger);
	restore_mac();
	capture_ret = capture_owned ? stop_capture() : 0;
	output_ret = output_owned ? stop_output() : 0;
	zassert_ok(capture_ret);
	zassert_ok(output_ret);
}

ZTEST_SUITE(stm32_ptp_capture, NULL, NULL, before, after, NULL);
