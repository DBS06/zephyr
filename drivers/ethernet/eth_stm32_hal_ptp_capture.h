/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_ETHERNET_ETH_STM32_HAL_PTP_CAPTURE_H_
#define ZEPHYR_DRIVERS_ETHERNET_ETH_STM32_HAL_PTP_CAPTURE_H_

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <zephyr/irq.h>
#include <zephyr/precision_timing/precision_clock_capture.h>
#include <zephyr/sys/clock.h>

/* Single writer: the normal Ethernet ISR on a uniprocessor. Threads exclude
 * it while changing sessions or taking a snapshot, never during callbacks.
 */
struct eth_stm32_ptp_capture_state {
	struct precision_clock_capture_config config;
	struct precision_clock_capture_sample latest;
	bool owned;
	bool armed;
	bool valid;
};

static inline void eth_stm32_ptp_capture_loss(struct eth_stm32_ptp_capture_state *state)
{
	if (state->latest.lost_count != UINT32_MAX) {
		state->latest.lost_count++;
	}
}

static inline void eth_stm32_ptp_capture_publish(struct eth_stm32_ptp_capture_state *state,
						 uint32_t seconds, uint32_t nanoseconds)
{
	if (!state->armed) {
		return;
	}
	if (nanoseconds >= NSEC_PER_SEC) {
		eth_stm32_ptp_capture_loss(state);
		return;
	}

	state->latest.timestamp_ns = (precision_time_t)seconds * NSEC_PER_SEC + nanoseconds;
	state->latest.sequence++;
	state->valid = true;
	if ((state->config.flags & PRECISION_CLOCK_CAPTURE_SINGLE_SHOT) != 0U) {
		state->armed = false;
	}

	if (state->config.callback != NULL) {
		state->config.callback(0U, &state->latest, state->config.user_data);
	}
}

static inline int eth_stm32_ptp_capture_latest(const struct eth_stm32_ptp_capture_state *state,
					       struct precision_clock_capture_sample *sample)
{
	unsigned int key = irq_lock();
	bool valid = state->valid;

	if (valid) {
		*sample = state->latest;
	}
	irq_unlock(key);

	return valid ? 0 : -ENODATA;
}

#endif /* ZEPHYR_DRIVERS_ETHERNET_ETH_STM32_HAL_PTP_CAPTURE_H_ */
