/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-FileCopyrightText: Copyright (c) 2026 Philipp Steiner
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/drivers/counter.h>
#include <zephyr/drivers/ptp_clock.h>
#include <zephyr/irq_offload.h>
#include <zephyr/kernel.h>
#include <zephyr/precision_timing/precision_clock_capture.h>
#include <zephyr/precision_timing/precision_clock_output.h>
#include <zephyr/precision_timing/precision_clock_ptp.h>
#include <zephyr/ztest.h>

#define RISING  PRECISION_CLOCK_CAPTURE_RISING_EDGE
#define FALLING PRECISION_CLOCK_CAPTURE_FALLING_EDGE

static const struct precision_clock_capture_config poll_config = {
	.flags = RISING | PRECISION_CLOCK_CAPTURE_CONTINUOUS,
};

static const struct precision_clock_capture_channel_caps inputs[] = {
	{
		.flags = RISING | PRECISION_CLOCK_CAPTURE_CONTINUOUS,
		.resolution_ns = 10,
	},
	{
		.flags = RISING | FALLING | PRECISION_CLOCK_CAPTURE_CONTINUOUS |
			 PRECISION_CLOCK_CAPTURE_SINGLE_SHOT | PRECISION_CLOCK_CAPTURE_CAP_ISR |
			 PRECISION_CLOCK_CAPTURE_CAP_LOSS_DETECTION,
		.resolution_ns = 10,
	},
};

/* Physical pin 0 can also drive a waveform. Pin 1 is input only. */
static const struct precision_clock_output_channel_caps output = {
	.flags = PRECISION_CLOCK_OUTPUT_CAP_WAVEFORM |
		 PRECISION_CLOCK_OUTPUT_CAP_PROGRAMMABLE_WIDTH,
	.resolution_ns = 10,
	.min_lead_time_ns = 100,
	.min_period_ns = 100,
	.max_period_ns = 2000000000LL,
	.min_pulse_width_ns = 20,
	.max_pulse_width_ns = NSEC_PER_SEC,
};

static const struct precision_clock_output_config waveform = {
	.kind = PRECISION_CLOCK_OUTPUT_KIND_WAVEFORM,
	.waveform = {
		.first_rising_time = 12LL * NSEC_PER_SEC,
		.period_ns = NSEC_PER_SEC,
		.width_policy = PRECISION_CLOCK_OUTPUT_WIDTH_EXACT,
		.pulse_width_ns = 100 * NSEC_PER_MSEC,
	},
};

struct pin {
	enum { PIN_IDLE, PIN_INPUT, PIN_OUTPUT } owner;
	struct precision_clock_capture_config config;
	struct precision_clock_capture_sample sample;
	bool valid;
};

struct capture_device {
	struct pin pins[ARRAY_SIZE(inputs)];
	struct precision_clock_output_config waveform;
	int caps_error;
	int start_error;
	int stop_error;
	int latest_error;
	unsigned int caps_calls;
};

static int clock_get(const struct device *dev, struct net_ptp_time *tm)
{
	*tm = (struct net_ptp_time){.second = 10, .nanosecond = 500000000};
	return 0;
}

static int capture_caps(const struct device *dev, struct precision_clock_capture_caps *caps)
{
	struct capture_device *data = dev->data;

	data->caps_calls++;
	if (data->caps_error != 0) {
		return data->caps_error;
	}
	*caps = (struct precision_clock_capture_caps){
		.channel_count = ARRAY_SIZE(inputs),
		.channels = inputs,
	};
	return 0;
}

static int capture_start(const struct device *dev, uint32_t channel,
			 const struct precision_clock_capture_config *config)
{
	struct capture_device *data = dev->data;

	if (channel >= ARRAY_SIZE(inputs)) {
		return -ENOTSUP;
	}
	if (data->pins[channel].owner != PIN_IDLE) {
		return -EBUSY;
	}
	if (data->start_error != 0) {
		return data->start_error;
	}
	data->pins[channel] = (struct pin){.owner = PIN_INPUT, .config = *config};
	return 0;
}

static int capture_stop(const struct device *dev, uint32_t channel)
{
	struct capture_device *data = dev->data;

	if (channel >= ARRAY_SIZE(inputs)) {
		return -ENOTSUP;
	}
	if (data->pins[channel].owner == PIN_INPUT) {
		if (data->stop_error != 0) {
			return data->stop_error;
		}
		data->pins[channel] = (struct pin){0};
	}
	return 0;
}

static int capture_latest(const struct device *dev, uint32_t channel,
			  struct precision_clock_capture_sample *sample)
{
	struct capture_device *data = dev->data;

	if (channel >= ARRAY_SIZE(inputs)) {
		return -ENOTSUP;
	}
	if (data->latest_error != 0) {
		return data->latest_error;
	}
	if (!data->pins[channel].valid) {
		return -ENODATA;
	}
	*sample = data->pins[channel].sample;
	return 0;
}

static int output_caps(const struct device *dev, struct precision_clock_output_caps *caps)
{
	*caps = (struct precision_clock_output_caps){.channel_count = 1, .channels = &output};
	return 0;
}

static int output_start(const struct device *dev, uint32_t channel,
			const struct precision_clock_output_config *config)
{
	struct capture_device *data = dev->data;

	if (channel != 0) {
		return -ENOTSUP;
	}
	if (data->pins[channel].owner != PIN_IDLE) {
		return -EBUSY;
	}
	data->pins[channel].owner = PIN_OUTPUT;
	data->waveform = *config;
	return 0;
}

static int output_stop(const struct device *dev, uint32_t channel)
{
	struct capture_device *data = dev->data;

	if (channel != 0) {
		return -ENOTSUP;
	}
	if (data->pins[channel].owner == PIN_OUTPUT) {
		data->pins[channel].owner = PIN_IDLE;
	}
	return 0;
}

static int output_status(const struct device *dev, uint32_t channel,
			 struct precision_clock_output_status *status)
{
	struct capture_device *data = dev->data;

	if (channel != 0) {
		return -ENOTSUP;
	}
	*status = (struct precision_clock_output_status){
		.configured = data->pins[channel].owner == PIN_OUTPUT,
		.config = data->waveform,
	};
	return 0;
}

static const struct precision_clock_output_provider output_provider = {
	.get_caps = output_caps,
	.start = output_start,
	.stop = output_stop,
	.get_status = output_status,
};

static const struct precision_clock_capture_provider full_provider = {
	.get_caps = capture_caps,
	.start = capture_start,
	.stop = capture_stop,
	.get_latest = capture_latest,
};

static struct precision_clock_capture_provider provider;
static struct capture_device fake;

static DEVICE_API(ptp_clock, capture_api) = {
	.get = clock_get,
	.capture = &provider,
	.output = &output_provider,
};

DEVICE_DEFINE(ptp_capture, "ptp_capture", NULL, NULL, &fake, NULL, POST_KERNEL,
	      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &capture_api);

static DEVICE_API(ptp_clock, no_capture_api) = {
	.get = clock_get,
};

DEVICE_DEFINE(ptp_no_capture, "ptp_no_capture", NULL, NULL, NULL, NULL, POST_KERNEL,
	      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &no_capture_api);

static DEVICE_API(counter, counter_api);

DEVICE_DEFINE(non_ptp_counter, "non_ptp_counter", NULL, NULL, NULL, NULL, POST_KERNEL,
	      CONFIG_KERNEL_INIT_PRIORITY_DEVICE, &counter_api);

static const struct precision_clock *init_clock(struct precision_clock_ptp_adapter *adapter)
{
	fake = (struct capture_device){0};
	provider = full_provider;
	precision_clock_ptp_init(adapter, DEVICE_GET(ptp_capture));
	return precision_clock_ptp_get(adapter);
}

struct edge {
	uint32_t channel;
	uint32_t polarity;
	precision_time_t timestamp_ns;
};

/* Only synchronous irq_offload() calls can produce events in this fixture. */
static void edge_isr(const void *arg)
{
	const struct edge *edge = arg;
	struct pin *pin = &fake.pins[edge->channel];
	const struct precision_clock_capture_config *config = &pin->config;

	if (pin->owner != PIN_INPUT || (config->flags & edge->polarity) == 0U ||
	    (pin->valid && (config->flags & PRECISION_CLOCK_CAPTURE_SINGLE_SHOT) != 0U)) {
		return;
	}
	pin->sample.timestamp_ns = edge->timestamp_ns;
	pin->sample.sequence++;
	pin->valid = true;
	if (config->callback != NULL) {
		config->callback(edge->channel, &pin->sample, config->user_data);
	}
}

static void inject_edge(uint32_t channel, uint32_t polarity, precision_time_t timestamp_ns)
{
	const struct edge edge = {channel, polarity, timestamp_ns};

	irq_offload(edge_isr, &edge);
}

struct observer {
	unsigned int count;
	bool in_isr;
	uint32_t channel;
	struct precision_clock_capture_sample sample;
};

static void observe(uint32_t channel, const struct precision_clock_capture_sample *sample,
		    void *user_data)
{
	struct observer *observer = user_data;

	observer->count++;
	observer->in_isr = k_is_in_isr();
	observer->channel = channel;
	observer->sample = *sample;
}

static void check_latest(const struct precision_clock *clk, uint32_t channel, uint32_t sequence,
			 precision_time_t timestamp_ns)
{
	struct precision_clock_capture_sample sample;

	zassert_ok(precision_clock_capture_get_latest(clk, channel, &sample));
	zassert_equal(sample.sequence, sequence);
	zassert_equal(sample.timestamp_ns, timestamp_ns);
	zassert_equal(sample.lost_count, 0);
}

static void check_unavailable(const struct precision_clock *clk, int error)
{
	struct precision_clock_capture_caps caps;
	struct precision_clock_capture_sample sample;

	zassert_equal(precision_clock_capture_get_caps(clk, &caps), error);
	zassert_equal(precision_clock_capture_start(clk, 0, &poll_config), error);
	zassert_equal(precision_clock_capture_stop(clk, 0), error);
	zassert_equal(precision_clock_capture_get_latest(clk, 0, &sample), error);
}

ZTEST(precision_timing, test_ptp_capture_absent_provider_and_invalid_adapter)
{
	struct precision_clock_ptp_adapter adapter;

	precision_clock_ptp_init(&adapter, DEVICE_GET(ptp_no_capture));
	check_unavailable(precision_clock_ptp_get(&adapter), -ENOTSUP);
	adapter.dev = NULL;
	check_unavailable(precision_clock_ptp_get(&adapter), -EINVAL);
	adapter.precision_clk.data = NULL;
	check_unavailable(precision_clock_ptp_get(&adapter), -EINVAL);
}

ZTEST(precision_timing, test_ptp_capture_rejects_non_ptp_device)
{
	struct precision_clock_ptp_adapter adapter;

	precision_clock_ptp_init(&adapter, DEVICE_GET(non_ptp_counter));
	check_unavailable(precision_clock_ptp_get(&adapter), -EINVAL);
}

ZTEST(precision_timing, test_ptp_capture_requires_complete_provider)
{
	struct precision_clock_ptp_adapter adapter;
	const struct precision_clock *clk = init_clock(&adapter);
	struct precision_clock_capture_caps caps;
	struct precision_clock_capture_sample sample;

	provider.get_caps = NULL;
	zassert_equal(precision_clock_capture_get_caps(clk, &caps), -ENOTSUP);
	zassert_equal(precision_clock_capture_start(clk, 0, &poll_config), -ENOTSUP);
	provider = full_provider;
	provider.start = NULL;
	zassert_equal(precision_clock_capture_start(clk, 0, &poll_config), -ENOTSUP);
	provider = full_provider;
	provider.stop = NULL;
	zassert_equal(precision_clock_capture_stop(clk, 0), -ENOTSUP);
	zassert_equal(precision_clock_capture_start(clk, 0, &poll_config), -ENOTSUP);
	provider = full_provider;
	provider.get_latest = NULL;
	zassert_equal(precision_clock_capture_get_latest(clk, 0, &sample), -ENOTSUP);
	zassert_equal(precision_clock_capture_start(clk, 0, &poll_config), -ENOTSUP);
	provider = full_provider;
	zassert_ok(precision_clock_capture_start(clk, 0, &poll_config));
	zassert_ok(precision_clock_capture_stop(clk, 0));
}

ZTEST(precision_timing, test_ptp_capture_polling_and_invalid_indices)
{
	struct precision_clock_ptp_adapter adapter;
	const struct precision_clock *clk = init_clock(&adapter);
	struct precision_clock_capture_caps caps;
	struct precision_clock_capture_sample sample;
	struct precision_clock_capture_config config = poll_config;
	struct observer observer = {0};

	zassert_ok(precision_clock_capture_get_caps(clk, &caps));
	zassert_equal(caps.channel_count, 2);
	zassert_equal(caps.channels[1].flags, inputs[1].flags);
	zassert_equal(precision_clock_capture_start(clk, 2, &config), -ENOTSUP);
	zassert_equal(precision_clock_capture_stop(clk, 2), -ENOTSUP);
	zassert_equal(precision_clock_capture_get_latest(clk, 2, &sample), -ENOTSUP);
	config.callback = observe;
	config.user_data = &observer;
	zassert_equal(precision_clock_capture_start(clk, 0, &config), -ENOTSUP);
	zassert_ok(precision_clock_capture_stop(clk, 0));
	zassert_ok(precision_clock_capture_start(clk, 0, &poll_config));
	inject_edge(0, FALLING, 90);
	zassert_equal(precision_clock_capture_get_latest(clk, 0, &sample), -ENODATA);
	inject_edge(0, RISING, 100);
	inject_edge(0, RISING, 200);
	check_latest(clk, 0, 2, 200);
	check_latest(clk, 0, 2, 200);
	zassert_equal(observer.count, 0);
	zassert_ok(precision_clock_capture_stop(clk, 0));
	zassert_equal(precision_clock_capture_get_latest(clk, 0, &sample), -ENODATA);
}

ZTEST(precision_timing, test_ptp_capture_latched_time_and_restart)
{
	struct precision_clock_ptp_adapter adapter;
	const struct precision_clock *clk = init_clock(&adapter);
	struct precision_clock_capture_sample sample;
	struct observer first = {0};
	struct observer next = {0};
	struct precision_clock_capture_config config = {
		.flags = FALLING | PRECISION_CLOCK_CAPTURE_SINGLE_SHOT,
		.callback = observe,
		.user_data = &first,
	};
	precision_time_t now;

	zassert_ok(precision_clock_capture_start(clk, 1, &config));
	/* Reuse the caller's storage immediately; the active session owns its copy. */
	config.flags = poll_config.flags;
	config.user_data = &next;
	zassert_ok(precision_clock_read(clk, &now));
	zassert_true(now > 10000000000LL);
	inject_edge(1, RISING, 9999999980LL);
	zassert_equal(first.count, 0);
	inject_edge(1, FALLING, 9999999990LL);
	zassert_equal(first.count, 1);
	zassert_true(first.in_isr);
	zassert_equal(first.channel, 1);
	zassert_equal(first.sample.timestamp_ns, 9999999990LL);
	zassert_equal(first.sample.sequence, 1);
	zassert_equal(first.sample.lost_count, 0);
	inject_edge(1, FALLING, 10000000010LL);
	check_latest(clk, 1, 1, 9999999990LL);
	zassert_equal(precision_clock_capture_start(clk, 1, &config), -EBUSY);
	zassert_ok(precision_clock_capture_stop(clk, 1));
	inject_edge(1, FALLING, 10000000020LL);
	zassert_equal(precision_clock_capture_get_latest(clk, 1, &sample), -ENODATA);
	zassert_equal(next.count, 0);

	zassert_ok(precision_clock_capture_start(clk, 1, &config));
	zassert_equal(precision_clock_capture_get_latest(clk, 1, &sample), -ENODATA);
	inject_edge(1, FALLING, 10000000030LL);
	inject_edge(1, RISING, 10000000040LL);
	zassert_equal(next.count, 1);
	zassert_equal(next.sample.sequence, 1);
	zassert_equal(next.sample.timestamp_ns, 10000000040LL);
	inject_edge(1, RISING, 10000000050LL);
	zassert_equal(next.count, 2);
	zassert_true(next.in_isr);
	zassert_equal(next.sample.sequence, 2);
	zassert_equal(next.sample.timestamp_ns, 10000000050LL);
	check_latest(clk, 1, 2, 10000000050LL);
	zassert_equal(first.count, 1);
	zassert_ok(precision_clock_capture_stop(clk, 1));
	inject_edge(1, RISING, 10000000060LL);
	zassert_equal(next.count, 2);
}

ZTEST(precision_timing, test_ptp_capture_errors_and_stop_retry)
{
	struct precision_clock_ptp_adapter adapter;
	const struct precision_clock *clk = init_clock(&adapter);
	struct precision_clock_capture_caps caps;
	struct precision_clock_capture_sample sample;
	struct observer observer = {0};
	struct precision_clock_capture_config config = {
		.flags = RISING | PRECISION_CLOCK_CAPTURE_CONTINUOUS,
		.callback = observe,
		.user_data = &observer,
	};
	unsigned int queries;

	fake.caps_error = -EIO;
	zassert_equal(precision_clock_capture_get_caps(clk, &caps), -EIO);
	zassert_equal(precision_clock_capture_start(clk, 1, &config), -EIO);
	fake.caps_error = 0;
	fake.start_error = -ENOSPC;
	zassert_equal(precision_clock_capture_start(clk, 1, &config), -ENOSPC);
	inject_edge(1, RISING, 100);
	zassert_equal(observer.count, 0);
	zassert_equal(precision_clock_capture_get_latest(clk, 1, &sample), -ENODATA);
	fake.start_error = 0;
	zassert_ok(precision_clock_capture_start(clk, 1, &config));
	inject_edge(1, RISING, 200);
	zassert_equal(observer.count, 1);
	fake.latest_error = -EAGAIN;
	zassert_equal(precision_clock_capture_get_latest(clk, 1, &sample), -EAGAIN);
	fake.latest_error = 0;
	fake.stop_error = -ETIMEDOUT;
	zassert_equal(precision_clock_capture_stop(clk, 1), -ETIMEDOUT);
	zassert_equal(precision_clock_capture_start(clk, 1, &poll_config), -EBUSY);

	queries = fake.caps_calls;
	fake.caps_error = -EIO;
	check_latest(clk, 1, 1, 200);
	fake.stop_error = 0;
	zassert_ok(precision_clock_capture_stop(clk, 1));
	inject_edge(1, RISING, 300);
	zassert_equal(observer.count, 1);
	zassert_equal(precision_clock_capture_get_latest(clk, 1, &sample), -ENODATA);
	zassert_equal(fake.caps_calls, queries);
	fake.caps_error = 0;
	zassert_ok(precision_clock_capture_start(clk, 1, &poll_config));
	zassert_ok(precision_clock_capture_stop(clk, 1));
}

ZTEST(precision_timing, test_ptp_capture_pin_ownership_across_adapters)
{
	struct precision_clock_ptp_adapter a, b;
	const struct precision_clock *out = init_clock(&a);
	const struct precision_clock *in;
	struct precision_clock_output_status status;

	precision_clock_ptp_init(&b, DEVICE_GET(ptp_capture));
	in = precision_clock_ptp_get(&b);
	zassert_ok(precision_clock_output_start(out, 0, &waveform));
	zassert_equal(precision_clock_capture_start(in, 0, &poll_config), -EBUSY);
	zassert_ok(precision_clock_capture_stop(in, 0));
	zassert_ok(precision_clock_capture_start(in, 1, &poll_config));
	inject_edge(1, RISING, 100);
	check_latest(in, 1, 1, 100);
	zassert_ok(precision_clock_output_get_status(out, 0, &status));
	zassert_true(status.configured);
	zassert_equal(status.config.waveform.first_rising_time,
		      waveform.waveform.first_rising_time);
	zassert_ok(precision_clock_output_stop(out, 0));
	inject_edge(1, RISING, 200);
	check_latest(in, 1, 2, 200);

	zassert_ok(precision_clock_capture_start(in, 0, &poll_config));
	inject_edge(0, RISING, 300);
	zassert_equal(precision_clock_capture_start(out, 0, &poll_config), -EBUSY);
	zassert_equal(precision_clock_output_start(out, 0, &waveform), -EBUSY);
	zassert_ok(precision_clock_output_stop(out, 0));
	inject_edge(0, RISING, 400);
	check_latest(in, 0, 2, 400);
	check_latest(in, 1, 2, 200);
	zassert_ok(precision_clock_capture_stop(in, 0));
	zassert_ok(precision_clock_capture_stop(in, 1));
	zassert_ok(precision_clock_output_start(out, 0, &waveform));
	zassert_ok(precision_clock_output_stop(out, 0));
}
