/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/kernel.h>
#include <zephyr/precision_timing/precision_clock_capture.h>

#define CAPTURE_EDGES (PRECISION_CLOCK_CAPTURE_RISING_EDGE | PRECISION_CLOCK_CAPTURE_FALLING_EDGE)
#define CAPTURE_MODES (PRECISION_CLOCK_CAPTURE_CONTINUOUS | PRECISION_CLOCK_CAPTURE_SINGLE_SHOT)

static int capture_check_clock(const struct precision_clock *precision_clk)
{
	if (k_is_in_isr()) {
		return -EWOULDBLOCK;
	}

	if (precision_clk == NULL || precision_clk->api == NULL) {
		return -EINVAL;
	}

	return 0;
}

static int capture_query(const struct precision_clock *precision_clk,
			 struct precision_clock_capture_caps *caps)
{
	int ret;

	if (precision_clk->api->capture_get_caps == NULL) {
		return -ENOTSUP;
	}

	ret = precision_clk->api->capture_get_caps(precision_clk, caps);
	if (ret == 0 && caps->channel_count != 0U && caps->channels == NULL) {
		return -EINVAL;
	}

	return ret;
}

int precision_clock_capture_get_caps(const struct precision_clock *precision_clk,
				     struct precision_clock_capture_caps *caps)
{
	int ret = capture_check_clock(precision_clk);

	if (ret != 0) {
		return ret;
	}
	if (caps == NULL) {
		return -EINVAL;
	}

	return capture_query(precision_clk, caps);
}

int precision_clock_capture_start(const struct precision_clock *precision_clk, uint32_t channel,
				  const struct precision_clock_capture_config *config)
{
	struct precision_clock_capture_caps caps;
	const struct precision_clock_capture_channel_caps *input;
	int ret = capture_check_clock(precision_clk);

	if (ret != 0) {
		return ret;
	}
	if (config == NULL || !is_power_of_two(config->flags & CAPTURE_EDGES) ||
	    !is_power_of_two(config->flags & CAPTURE_MODES) ||
	    (config->flags & ~(CAPTURE_EDGES | CAPTURE_MODES)) != 0U) {
		return -EINVAL;
	}
	if (precision_clk->api->capture_start == NULL || precision_clk->api->capture_stop == NULL ||
	    precision_clk->api->capture_get_latest == NULL) {
		return -ENOTSUP;
	}

	ret = capture_query(precision_clk, &caps);
	if (ret != 0) {
		return ret;
	}
	if (channel >= caps.channel_count) {
		return -ENOTSUP;
	}

	input = &caps.channels[channel];
	if (input->resolution_ns <= 0) {
		return -EINVAL;
	}
	if ((config->flags & ~input->flags) != 0U ||
	    (config->callback != NULL && (input->flags & PRECISION_CLOCK_CAPTURE_CAP_ISR) == 0U)) {
		return -ENOTSUP;
	}

	return precision_clk->api->capture_start(precision_clk, channel, config);
}

int precision_clock_capture_stop(const struct precision_clock *precision_clk, uint32_t channel)
{
	int ret = capture_check_clock(precision_clk);

	if (ret != 0) {
		return ret;
	}
	if (precision_clk->api->capture_stop == NULL) {
		return -ENOTSUP;
	}

	return precision_clk->api->capture_stop(precision_clk, channel);
}

int precision_clock_capture_get_latest(const struct precision_clock *precision_clk,
				       uint32_t channel,
				       struct precision_clock_capture_sample *sample)
{
	int ret = capture_check_clock(precision_clk);

	if (ret != 0) {
		return ret;
	}
	if (sample == NULL) {
		return -EINVAL;
	}
	if (precision_clk->api->capture_get_latest == NULL) {
		return -ENOTSUP;
	}

	return precision_clk->api->capture_get_latest(precision_clk, channel, sample);
}
