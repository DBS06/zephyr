/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-FileCopyrightText: Copyright (c) 2026 Philipp Steiner
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>
#include <stdint.h>

#include <zephyr/kernel.h>
#include <zephyr/precision_timing/precision_clock_capture.h>
#include <zephyr/sys/util.h>
#include <zephyr/ztest.h>

#include "eth_stm32_hal_ptp_capture.h"

struct callback_record {
	struct precision_clock_capture_sample sample;
	uint32_t calls;
};

static void record_sample(uint32_t channel, const struct precision_clock_capture_sample *sample,
			  void *user_data)
{
	struct callback_record *record = user_data;

	ARG_UNUSED(channel);
	record->sample = *sample;
	record->calls++;
}

static struct eth_stm32_ptp_capture_state capture_session(uint32_t mode,
							 struct callback_record *record)
{
	return (struct eth_stm32_ptp_capture_state){
		.config = {
			.flags = PRECISION_CLOCK_CAPTURE_RISING_EDGE | mode,
			.callback = record != NULL ? record_sample : NULL,
			.user_data = record,
		},
		.owned = true,
		.armed = true,
	};
}

static void check_sample(const struct precision_clock_capture_sample *sample,
			 precision_time_t timestamp_ns, uint32_t sequence, uint32_t lost_count)
{
	zassert_equal(sample->timestamp_ns, timestamp_ns);
	zassert_equal(sample->sequence, sequence);
	zassert_equal(sample->lost_count, lost_count);
}

static void check_latest(const struct eth_stm32_ptp_capture_state *state,
			 precision_time_t timestamp_ns, uint32_t sequence, uint32_t lost_count)
{
	struct precision_clock_capture_sample sample;

	zassert_ok(eth_stm32_ptp_capture_latest(state, &sample));
	check_sample(&sample, timestamp_ns, sequence, lost_count);
}

ZTEST(stm32_ptp_capture_timing, test_mac_rollover_and_backward_step)
{
	static const struct {
		uint32_t seconds;
		uint32_t nanoseconds;
		precision_time_t expected_ns;
	} edges[] = {
		{9U, 999999990U, 9999999990LL},
		{10U, 0U, 10000000000LL},
		{3U, 42U, 3000000042LL},
		{UINT32_MAX, 999999999U, 4294967295999999999LL},
	};
	struct callback_record record = {0};
	struct eth_stm32_ptp_capture_state state =
		capture_session(PRECISION_CLOCK_CAPTURE_CONTINUOUS, &record);

	for (uint32_t i = 0U; i < ARRAY_SIZE(edges); i++) {
		eth_stm32_ptp_capture_publish(&state, edges[i].seconds, edges[i].nanoseconds);
		zassert_equal(record.calls, i + 1U);
		check_sample(&record.sample, edges[i].expected_ns, i + 1U, 0U);
		check_latest(&state, edges[i].expected_ns, i + 1U, 0U);
	}
}

ZTEST(stm32_ptp_capture_timing, test_invalid_timestamp_and_coalesced_loss)
{
	struct callback_record record = {0};
	struct eth_stm32_ptp_capture_state state =
		capture_session(PRECISION_CLOCK_CAPTURE_CONTINUOUS, &record);

	eth_stm32_ptp_capture_publish(&state, 1U, 10U);
	eth_stm32_ptp_capture_publish(&state, 2U, NSEC_PER_SEC);
	zassert_equal(record.calls, 1U);
	check_latest(&state, 1000000010LL, 1U, 1U);

	/* One coalesced overrun indication adds one to the lower bound. */
	eth_stm32_ptp_capture_loss(&state);
	check_latest(&state, 1000000010LL, 1U, 2U);
	eth_stm32_ptp_capture_publish(&state, 3U, 20U);
	zassert_equal(record.calls, 2U);
	check_sample(&record.sample, 3000000020LL, 2U, 2U);
	check_latest(&state, 3000000020LL, 2U, 2U);
}

ZTEST(stm32_ptp_capture_timing, test_sequence_wrap_and_loss_saturation)
{
	struct eth_stm32_ptp_capture_state state =
		capture_session(PRECISION_CLOCK_CAPTURE_CONTINUOUS, NULL);

	state.latest.sequence = UINT32_MAX;
	state.latest.lost_count = UINT32_MAX - 1U;
	eth_stm32_ptp_capture_loss(&state);
	eth_stm32_ptp_capture_loss(&state);
	eth_stm32_ptp_capture_publish(&state, 0U, 0U);
	check_latest(&state, 0, 0U, UINT32_MAX);
	eth_stm32_ptp_capture_publish(&state, 0U, 1U);
	check_latest(&state, 1, 1U, UINT32_MAX);
}

ZTEST(stm32_ptp_capture_timing, test_single_shot_until_first_valid_edge)
{
	struct callback_record record = {0};
	struct eth_stm32_ptp_capture_state state =
		capture_session(PRECISION_CLOCK_CAPTURE_SINGLE_SHOT, &record);
	struct precision_clock_capture_sample sample;

	zassert_equal(eth_stm32_ptp_capture_latest(&state, &sample), -ENODATA);
	eth_stm32_ptp_capture_publish(&state, 1U, NSEC_PER_SEC);
	zassert_equal(eth_stm32_ptp_capture_latest(&state, &sample), -ENODATA);
	zassert_equal(record.calls, 0U);
	zassert_true(state.armed);

	eth_stm32_ptp_capture_publish(&state, 2U, 0U);
	zassert_false(state.armed);
	zassert_true(state.owned);
	eth_stm32_ptp_capture_publish(&state, 3U, 0U);
	zassert_equal(record.calls, 1U);
	check_sample(&record.sample, 2000000000LL, 1U, 1U);
	check_latest(&state, 2000000000LL, 1U, 1U);
}

ZTEST(stm32_ptp_capture_timing, test_disarm_ignores_late_events)
{
	struct callback_record record = {0};
	struct eth_stm32_ptp_capture_state state =
		capture_session(PRECISION_CLOCK_CAPTURE_CONTINUOUS, &record);

	eth_stm32_ptp_capture_publish(&state, 1U, 0U);
	state.armed = false;
	eth_stm32_ptp_capture_publish(&state, 2U, 0U);
	eth_stm32_ptp_capture_publish(&state, 2U, NSEC_PER_SEC);
	zassert_equal(record.calls, 1U);
	check_latest(&state, 1000000000LL, 1U, 0U);
}

#define STREAM_HZ 48000U
#define POLL_HZ   4U

BUILD_ASSERT(CONFIG_SYS_CLOCK_TICKS_PER_SEC == STREAM_HZ);

/* The thread reads only through capture_latest() until the timer has stopped. */
static struct stream_context {
	struct eth_stm32_ptp_capture_state state;
	uint32_t events;
	uint32_t callbacks;
	uint32_t mismatches;
} stream;

static precision_time_t frame_time(uint32_t index)
{
	return 12500000000LL + index * 1000000000LL / STREAM_HZ;
}

static void check_frame(uint32_t channel, const struct precision_clock_capture_sample *sample,
			void *user_data)
{
	uint32_t index = stream.callbacks++;

	if (!k_is_in_isr() || channel != 0U || user_data != &stream ||
	    sample->sequence != index + 1U || sample->timestamp_ns != frame_time(index) ||
	    sample->lost_count != 0U) {
		stream.mismatches++;
	}
}

static void publish_frame(struct k_timer *timer)
{
	precision_time_t timestamp_ns = frame_time(stream.events++);

	eth_stm32_ptp_capture_publish(&stream.state, timestamp_ns / NSEC_PER_SEC,
				      timestamp_ns % NSEC_PER_SEC);
	if (stream.events == STREAM_HZ) {
		k_timer_stop(timer);
	}
}

static K_TIMER_DEFINE(frame_timer, publish_frame, NULL);

ZTEST(stm32_ptp_capture_timing, test_48khz_isr_with_slow_reader)
{
	struct precision_clock_capture_sample polls[2U * POLL_HZ];
	int64_t start;
	uint32_t count = 0U;
	int ret = 0;

	stream = (struct stream_context){
		.state = capture_session(PRECISION_CLOCK_CAPTURE_CONTINUOUS, NULL),
	};
	stream.state.config.callback = check_frame;
	stream.state.config.user_data = &stream;

	/* Absolute deadlines keep the polling window bounded to two simulated seconds. */
	start = k_uptime_ticks();
	k_timer_start(&frame_timer, K_TIMEOUT_ABS_TICKS(start + 1), K_TICKS(1));
	while (count < ARRAY_SIZE(polls)) {
		k_sleep(K_TIMEOUT_ABS_TICKS(start + (count + 1U) * (STREAM_HZ / POLL_HZ)));
		ret = eth_stm32_ptp_capture_latest(&stream.state, &polls[count]);
		if (ret != 0) {
			break;
		}
		count++;
		if (polls[count - 1U].sequence == STREAM_HZ) {
			break;
		}
	}
	k_timer_stop(&frame_timer);

	zassert_ok(ret);
	for (uint32_t i = 0U; i < count; i++) {
		uint32_t sequence = polls[i].sequence;

		/* Either side of a racing timer expiry is a valid snapshot. */
		zassert_true(sequence > 0U && sequence <= STREAM_HZ);
		check_sample(&polls[i], frame_time(sequence - 1U), sequence, 0U);
	}
	zassert_equal(stream.events, STREAM_HZ);
	zassert_equal(stream.callbacks, STREAM_HZ);
	zassert_equal(stream.mismatches, 0U);
	check_latest(&stream.state, 13499979166LL, STREAM_HZ, 0U);
}

ZTEST_SUITE(stm32_ptp_capture_timing, NULL, NULL, NULL, NULL, NULL);
