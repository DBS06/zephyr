/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-FileCopyrightText: Copyright (c) 2026 Philipp Steiner
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/irq_offload.h>
#include <zephyr/kernel.h>
#include <zephyr/precision_timing/precision_clock_capture.h>
#include <zephyr/ztest.h>

#define RISING_CONTINUOUS (PRECISION_CLOCK_CAPTURE_RISING_EDGE | PRECISION_CLOCK_CAPTURE_CONTINUOUS)

static const struct precision_clock_capture_config poll_config = {
	.flags = RISING_CONTINUOUS,
};

static const struct precision_clock_capture_channel_caps channels[] = {
	{
		.flags = RISING_CONTINUOUS | PRECISION_CLOCK_CAPTURE_FALLING_EDGE |
			 PRECISION_CLOCK_CAPTURE_SINGLE_SHOT | PRECISION_CLOCK_CAPTURE_CAP_ISR,
		.resolution_ns = 10,
	},
	{
		.flags = RISING_CONTINUOUS,
		.resolution_ns = 20,
	},
};

struct capture_probe {
	struct precision_clock_capture_caps caps;
	struct isr_results *results;
	unsigned int calls;
	unsigned int starts;
};

static int probe_caps(const struct precision_clock *clk, struct precision_clock_capture_caps *caps)
{
	struct capture_probe *probe = clk->data;

	probe->calls++;
	*caps = probe->caps;
	return 0;
}

static int probe_start(const struct precision_clock *clk, uint32_t channel,
		       const struct precision_clock_capture_config *config)
{
	struct capture_probe *probe = clk->data;

	probe->calls++;
	probe->starts++;
	/* Distinguish requests reaching the provider from generic validation failures. */
	return -ENOSPC;
}

static int probe_stop(const struct precision_clock *clk, uint32_t channel)
{
	struct capture_probe *probe = clk->data;

	probe->calls++;
	return -EBUSY;
}

static int probe_latest(const struct precision_clock *clk, uint32_t channel,
			struct precision_clock_capture_sample *sample)
{
	struct capture_probe *probe = clk->data;

	probe->calls++;
	return -ENODATA;
}

static const struct precision_clock_api probe_api = {
	.capture_get_caps = probe_caps,
	.capture_start = probe_start,
	.capture_stop = probe_stop,
	.capture_get_latest = probe_latest,
};

static struct precision_clock probe_clock(struct capture_probe *probe)
{
	*probe = (struct capture_probe){
		.caps = {.channel_count = ARRAY_SIZE(channels), .channels = channels},
	};
	return (struct precision_clock){.api = &probe_api, .data = probe};
}

ZTEST(precision_timing, test_capture_invalid_arguments)
{
	struct capture_probe probe;
	struct precision_clock clk = probe_clock(&probe);
	struct precision_clock_capture_caps caps;
	struct precision_clock_capture_sample sample;
	const struct precision_clock no_api = {0};
	const struct precision_clock *invalid[] = {NULL, &no_api};

	ARRAY_FOR_EACH_PTR(invalid, p) {
		zassert_equal(precision_clock_capture_get_caps(*p, &caps), -EINVAL);
		zassert_equal(precision_clock_capture_start(*p, 0, &poll_config), -EINVAL);
		zassert_equal(precision_clock_capture_stop(*p, 0), -EINVAL);
		zassert_equal(precision_clock_capture_get_latest(*p, 0, &sample), -EINVAL);
	}
	zassert_equal(precision_clock_capture_get_caps(&clk, NULL), -EINVAL);
	zassert_equal(precision_clock_capture_start(&clk, 0, NULL), -EINVAL);
	zassert_equal(precision_clock_capture_get_latest(&clk, 0, NULL), -EINVAL);
	zassert_equal(probe.calls, 0);
}

ZTEST(precision_timing, test_capture_requires_complete_api_to_start)
{
	struct capture_probe probe;
	struct precision_clock clk = probe_clock(&probe);
	struct precision_clock_capture_caps caps;
	struct precision_clock_capture_sample sample;
	struct precision_clock_api api = probe_api;

	clk.api = &api;
	api.capture_get_caps = NULL;
	zassert_equal(precision_clock_capture_get_caps(&clk, &caps), -ENOTSUP);
	zassert_equal(precision_clock_capture_start(&clk, 0, &poll_config), -ENOTSUP);
	api = probe_api;
	api.capture_start = NULL;
	zassert_equal(precision_clock_capture_start(&clk, 0, &poll_config), -ENOTSUP);
	api = probe_api;
	api.capture_stop = NULL;
	zassert_equal(precision_clock_capture_stop(&clk, 0), -ENOTSUP);
	zassert_equal(precision_clock_capture_start(&clk, 0, &poll_config), -ENOTSUP);
	api = probe_api;
	api.capture_get_latest = NULL;
	zassert_equal(precision_clock_capture_get_latest(&clk, 0, &sample), -ENOTSUP);
	zassert_equal(precision_clock_capture_start(&clk, 0, &poll_config), -ENOTSUP);
	zassert_equal(probe.starts, 0);
}

ZTEST(precision_timing, test_capture_validates_channel_table)
{
	struct capture_probe probe;
	struct precision_clock clk = probe_clock(&probe);
	struct precision_clock_capture_caps caps;
	struct precision_clock_capture_channel_caps bad = channels[0];

	zassert_ok(precision_clock_capture_get_caps(&clk, &caps));
	zassert_equal(caps.channel_count, ARRAY_SIZE(channels));
	zassert_equal(caps.channels[1].resolution_ns, 20);
	zassert_equal(precision_clock_capture_start(&clk, caps.channel_count, &poll_config),
		      -ENOTSUP);
	probe.caps = (struct precision_clock_capture_caps){0};
	zassert_ok(precision_clock_capture_get_caps(&clk, &caps));
	zassert_equal(caps.channel_count, 0);
	zassert_equal(precision_clock_capture_start(&clk, 0, &poll_config), -ENOTSUP);

	probe.caps.channel_count = 1;
	zassert_equal(precision_clock_capture_get_caps(&clk, &caps), -EINVAL);
	zassert_equal(precision_clock_capture_start(&clk, 0, &poll_config), -EINVAL);
	probe.caps.channels = &bad;
	bad.resolution_ns = 0;
	zassert_equal(precision_clock_capture_start(&clk, 0, &poll_config), -EINVAL);
	bad.resolution_ns = -1;
	zassert_equal(precision_clock_capture_start(&clk, 0, &poll_config), -EINVAL);
	zassert_equal(probe.starts, 0);
}

ZTEST(precision_timing, test_capture_rejects_malformed_selectors)
{
	static const uint32_t invalid[] = {
		0,
		PRECISION_CLOCK_CAPTURE_RISING_EDGE,
		PRECISION_CLOCK_CAPTURE_CONTINUOUS,
		RISING_CONTINUOUS | PRECISION_CLOCK_CAPTURE_FALLING_EDGE,
		RISING_CONTINUOUS | PRECISION_CLOCK_CAPTURE_SINGLE_SHOT,
		RISING_CONTINUOUS | PRECISION_CLOCK_CAPTURE_CAP_ISR,
		RISING_CONTINUOUS | PRECISION_CLOCK_CAPTURE_CAP_ZERO_LATENCY,
		RISING_CONTINUOUS | PRECISION_CLOCK_CAPTURE_CAP_LOSS_DETECTION,
		RISING_CONTINUOUS | BIT(31),
	};
	struct capture_probe probe;
	struct precision_clock clk = probe_clock(&probe);

	ARRAY_FOR_EACH_PTR(invalid, flags) {
		struct precision_clock_capture_config config = {.flags = *flags};

		zassert_equal(precision_clock_capture_start(&clk, 0, &config), -EINVAL,
			      "flags 0x%x", *flags);
	}
	zassert_equal(probe.starts, 0);
}

static void count_callback(uint32_t channel, const struct precision_clock_capture_sample *sample,
			   void *user_data)
{
	unsigned int *count = user_data;

	(*count)++;
}

ZTEST(precision_timing, test_capture_checks_selected_channel_support)
{
	struct capture_probe probe;
	struct precision_clock clk = probe_clock(&probe);
	struct precision_clock_capture_config config = poll_config;
	unsigned int callbacks = 0;

	config.flags = PRECISION_CLOCK_CAPTURE_FALLING_EDGE | PRECISION_CLOCK_CAPTURE_CONTINUOUS;
	zassert_equal(precision_clock_capture_start(&clk, 1, &config), -ENOTSUP);
	config.flags = PRECISION_CLOCK_CAPTURE_RISING_EDGE | PRECISION_CLOCK_CAPTURE_SINGLE_SHOT;
	zassert_equal(precision_clock_capture_start(&clk, 1, &config), -ENOTSUP);
	config.flags = RISING_CONTINUOUS;
	config.callback = count_callback;
	config.user_data = &callbacks;
	zassert_equal(precision_clock_capture_start(&clk, 1, &config), -ENOTSUP);
	zassert_equal(probe.starts, 0);
	zassert_equal(precision_clock_capture_start(&clk, 1, &poll_config), -ENOSPC);
	zassert_equal(precision_clock_capture_start(&clk, 0, &config), -ENOSPC);
	zassert_equal(probe.starts, 2);
	zassert_equal(callbacks, 0);
}

struct isr_results {
	int caps;
	int start;
	int stop;
	int latest;
};

static void capture_control_isr(const void *arg)
{
	const struct precision_clock *clk = arg;
	struct precision_clock_capture_caps caps;
	struct precision_clock_capture_sample sample;
	struct capture_probe *probe = clk->data;
	struct isr_results *results = probe->results;

	results->caps = precision_clock_capture_get_caps(clk, &caps);
	results->start = precision_clock_capture_start(clk, 0, &poll_config);
	results->stop = precision_clock_capture_stop(clk, 0);
	results->latest = precision_clock_capture_get_latest(clk, 0, &sample);
}

ZTEST(precision_timing, test_capture_rejects_isr_before_dispatch)
{
	struct capture_probe probe;
	struct precision_clock clk = probe_clock(&probe);
	struct isr_results results = {0};

	probe.results = &results;
	irq_offload(capture_control_isr, &clk);
	zassert_equal(results.caps, -EWOULDBLOCK);
	zassert_equal(results.start, -EWOULDBLOCK);
	zassert_equal(results.stop, -EWOULDBLOCK);
	zassert_equal(results.latest, -EWOULDBLOCK);
	zassert_equal(probe.calls, 0);
}
