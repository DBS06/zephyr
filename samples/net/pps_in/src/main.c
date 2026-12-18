/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#include <errno.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/ethernet.h>
#include <zephyr/net/net_if.h>
#include <zephyr/precision_timing/precision_clock_capture.h>
#include <zephyr/precision_timing/precision_clock_ptp.h>

LOG_MODULE_REGISTER(pps_in, LOG_LEVEL_INF);

static const struct device *find_ptp_clock(void)
{
	struct net_if *iface = net_if_get_first_by_type(&NET_L2_GET_NAME(ETHERNET));
	const struct device *ptp_clock;

	if (iface == NULL) {
		return NULL;
	}

	ptp_clock = net_eth_get_ptp_clock(iface);
	return ptp_clock != NULL && device_is_ready(ptp_clock) ? ptp_clock : NULL;
}

int main(void)
{
	const uint32_t channel = DT_PROP(DT_PATH(zephyr_user), pps_input_channel);
	const struct precision_clock_capture_config config = {
		.flags = PRECISION_CLOCK_CAPTURE_RISING_EDGE | PRECISION_CLOCK_CAPTURE_CONTINUOUS,
	};
	struct precision_clock_ptp_adapter adapter;
	struct precision_clock_capture_sample sample;
	const struct precision_clock *precision_clk;
	const struct device *ptp_clock;
	uint32_t last_sequence = 0;
	uint32_t last_loss = 0;
	bool first = true;
	int ret;

	ptp_clock = find_ptp_clock();
	if (ptp_clock == NULL) {
		LOG_ERR("No ready Ethernet PTP clock");
		return -ENODEV;
	}

	precision_clock_ptp_init(&adapter, ptp_clock);
	precision_clk = precision_clock_ptp_get(&adapter);
	ret = precision_clock_capture_start(precision_clk, channel, &config);
	if (ret < 0) {
		LOG_ERR("Failed to start PPS capture: %d", ret);
		return ret;
	}

	LOG_INF("PPS capture started on channel %u", channel);
	while (1) {
		k_sleep(K_MSEC(250));

		ret = precision_clock_capture_get_latest(precision_clk, channel, &sample);
		if (ret == -ENODATA) {
			continue;
		}
		if (ret < 0) {
			LOG_ERR("Failed to read PPS capture: %d", ret);
			continue;
		}

		if (first || sample.sequence != last_sequence || sample.lost_count != last_loss) {
			LOG_INF("channel=%u sequence=%u timestamp_ns=%lld lost_at_least=%u",
				channel, sample.sequence, (long long)sample.timestamp_ns,
				sample.lost_count);
			last_sequence = sample.sequence;
			last_loss = sample.lost_count;
			first = false;
		}
	}
}
