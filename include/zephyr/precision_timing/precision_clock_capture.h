/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Hardware capture of external edges in a precision clock's timescale.
 */

#ifndef ZEPHYR_INCLUDE_ZEPHYR_PRECISION_TIMING_PRECISION_CLOCK_CAPTURE_H_
#define ZEPHYR_INCLUDE_ZEPHYR_PRECISION_TIMING_PRECISION_CLOCK_CAPTURE_H_

#include <stdint.h>

#include <zephyr/precision_timing/precision_clock.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Precision clock input capture
 * @defgroup precision_clock_capture Precision Clock Capture
 * @since 4.6
 * @version 0.1.0
 * @ingroup precision_timing
 * @{
 *
 * Capture observes a hardware-latched timestamp, not the clock value at
 * interrupt delivery. It neither disciplines the clock nor implies lock.
 * All four operations are thread-only and may block. Zero-latency ISRs must
 * not call them, even on channels supporting zero-latency delivery.
 */

/** Edge and mode selectors, followed by capability-only flags. */
enum precision_clock_capture_flags {
	/** Capture rising edges. */
	PRECISION_CLOCK_CAPTURE_RISING_EDGE = BIT(0),
	/** Capture falling edges. */
	PRECISION_CLOCK_CAPTURE_FALLING_EDGE = BIT(1),
	/** Deliver successive edges until stopped. */
	PRECISION_CLOCK_CAPTURE_CONTINUOUS = BIT(2),
	/** Disarm after the first valid sample; retain it and ownership until stopped. */
	PRECISION_CLOCK_CAPTURE_SINGLE_SHOT = BIT(3),
	/** Supports synchronous callback delivery in interrupt context. */
	PRECISION_CLOCK_CAPTURE_CAP_ISR = BIT(4),
	/** Delivery uses a kernel-service-free zero-latency ISR. Implies CAP_ISR. */
	PRECISION_CLOCK_CAPTURE_CAP_ZERO_LATENCY = BIT(5),
	/** Hardware can report missed captures, possibly coalesced. */
	PRECISION_CLOCK_CAPTURE_CAP_LOSS_DETECTION = BIT(6),
};

/** Capabilities of one capture channel. */
struct precision_clock_capture_channel_caps {
	/** Supported selectors and capabilities from @ref precision_clock_capture_flags. */
	uint32_t flags;
	/** Positive timestamp resolution in nanoseconds, not a bound on trigger delay. */
	precision_time_t resolution_ns;
};

/** Provider-owned metadata, immutable for the initialized clock's lifetime. */
struct precision_clock_capture_caps {
	/** Number of zero-based channels, possibly zero. */
	uint32_t channel_count;
	/** Read-only table; may be null only when @ref channel_count is zero. */
	const struct precision_clock_capture_channel_caps *channels;
};

/** Latest published edge and cumulative loss information for this session. */
struct precision_clock_capture_sample {
	/** Hardware timestamp in the owning clock's timescale. May step backwards. */
	precision_time_t timestamp_ns;
	/** Starts at one and increments modulo 2^32 per publication; zero is valid. */
	uint32_t sequence;
	/**
	 * Lower bound on missed captures since start, saturating at UINT32_MAX.
	 * Skipping publications between reads does not count as loss. Without
	 * @ref PRECISION_CLOCK_CAPTURE_CAP_LOSS_DETECTION hardware loss is unknown.
	 */
	uint32_t lost_count;
};

/**
 * @brief Receive one published edge synchronously in ISR context.
 *
 * Delivery is ordered per channel. Keep the callback short and nonblocking;
 * do not reenter the capture API. On a zero-latency channel no kernel services
 * may be used. Copy the sample if it is needed after the call.
 *
 * @param channel Zero-based channel index.
 * @param sample Borrowed sample, valid only during this callback.
 * @param user_data Application context supplied at start.
 */
typedef void (*precision_clock_capture_cb_t)(uint32_t channel,
					     const struct precision_clock_capture_sample *sample,
					     void *user_data);

/** Configuration copied by a successful start. */
struct precision_clock_capture_config {
	/** Exactly one edge and one mode, without capability flags. */
	uint32_t flags;
	/** Optional ISR callback. Null selects polling only. */
	precision_clock_capture_cb_t callback;
	/** Callback context; keep valid until stop succeeds. */
	void *user_data;
};

/**
 * @brief Discover the capture channels of a precision clock.
 *
 * @param precision_clk Clock to query.
 * @param caps Destination for the channel count and immutable channel table.
 *
 * @retval 0 on success, including when there are no channels.
 * @retval -EINVAL for an invalid argument, clock API or missing nonempty table.
 * @retval -ENOTSUP if discovery is unsupported.
 * @retval -EWOULDBLOCK if called from an ISR.
 * @return A provider-specific negative error code on failure.
 */
int precision_clock_capture_get_caps(const struct precision_clock *precision_clk,
				     struct precision_clock_capture_caps *caps);

/**
 * @brief Start capturing external edges.
 *
 * Only success grants ownership. A callback can run before a successful start
 * returns. Failure never installs a callback or authorizes stopping the channel.
 * A new session starts with no sample and zero loss.
 *
 * @param precision_clk Clock that timestamps the input.
 * @param channel Zero-based input channel index.
 * @param config Edge, mode and optional callback.
 *
 * @retval 0 on success.
 * @retval -EINVAL for invalid arguments, clock API, selectors, table or resolution.
 * @retval -ENOTSUP for missing operations, unsupported channel, selectors or callback.
 * @retval -EBUSY if a required resource is reserved or already in use.
 * @retval -EWOULDBLOCK if called from an ISR.
 * @return A provider-specific negative error code on failure.
 */
int precision_clock_capture_start(const struct precision_clock *precision_clk, uint32_t channel,
				  const struct precision_clock_capture_config *config);

/**
 * @brief Stop capture and synchronously drain callbacks.
 *
 * Only the successful starter may stop an owned input. Ownership is per device,
 * direction and channel, not per thread or adapter. Applications sharing a
 * channel must coordinate. On failure retain the callback context and ownership
 * until a retry succeeds, even if delivery has already stopped.
 *
 * @param precision_clk Clock that timestamps the input.
 * @param channel Zero-based input channel index.
 *
 * @retval 0 if idle or stopped, with no pending callbacks or retained sample.
 * @retval -EINVAL for an invalid clock or clock API.
 * @retval -ENOTSUP if stop or the channel is unsupported.
 * @retval -EWOULDBLOCK if called from an ISR.
 * @return A provider-specific negative error code on failure.
 */
int precision_clock_capture_stop(const struct precision_clock *precision_clk, uint32_t channel);

/**
 * @brief Copy the latest sample without consuming it, with or without a callback.
 *
 * @param precision_clk Clock that timestamps the input.
 * @param channel Zero-based input channel index.
 * @param sample Destination for a coherent snapshot.
 *
 * @retval 0 on success.
 * @retval -ENODATA before the first valid edge or after a successful stop.
 * @retval -EINVAL for an invalid argument or clock API.
 * @retval -ENOTSUP if latest-sample reporting or the channel is unsupported.
 * @retval -EWOULDBLOCK if called from an ISR.
 * @return A provider-specific negative error code on failure.
 */
int precision_clock_capture_get_latest(const struct precision_clock *precision_clk,
				       uint32_t channel,
				       struct precision_clock_capture_sample *sample);

/** @} */

/**
 * @brief Precision clock capture provider extension
 * @defgroup precision_clock_capture_provider Precision clock capture provider
 * @since 4.6
 * @version 0.1.0
 * @ingroup precision_clock_capture
 * @{
 *
 * Adapters forward the public types without timescale conversion. All hooks
 * are required to start. Validate channel indices even for stop and get_latest,
 * which bypass capability discovery. Serialize competing starts across adapters
 * and device functions, including output, on the actual shared resources.
 * Never stop another function's session.
 *
 * Finish fallible setup before enabling events. Copy the configuration and
 * reset sample validity, sequence and loss on success; retain no references on
 * failure. Publish before invoking the callback outside locks, without per-edge
 * allocation, work submission or thread wakeup. Count each known undeliverable
 * capture and one loss per observed coalesced overrun; never synthesize
 * timestamps. Keep validity independent of sequence wrap.
 *
 * Successful stop disables the source, discards pending events, drains callbacks,
 * invalidates the sample and releases references. A failed stop retains ownership
 * and callback data for retry. Protect reads against concurrent delivery and
 * start/stop, including on machines without atomic 64-bit loads.
 */

struct device;

/** Query the device's immutable capture channel table. */
typedef int (*precision_clock_capture_get_caps_t)(const struct device *dev,
						  struct precision_clock_capture_caps *caps);
/** Acquire and start an input as in @ref precision_clock_capture_start. */
typedef int (*precision_clock_capture_start_t)(const struct device *dev, uint32_t channel,
					       const struct precision_clock_capture_config *config);
/** Stop an input as in @ref precision_clock_capture_stop. */
typedef int (*precision_clock_capture_stop_t)(const struct device *dev, uint32_t channel);
/** Copy the latest sample as in @ref precision_clock_capture_get_latest. */
typedef int (*precision_clock_capture_get_latest_t)(const struct device *dev, uint32_t channel,
						    struct precision_clock_capture_sample *sample);

/** Device operations implementing @ref precision_clock_capture. */
struct precision_clock_capture_provider {
	/** Discover inputs. */
	precision_clock_capture_get_caps_t get_caps;
	/** Start a capture session. */
	precision_clock_capture_start_t start;
	/** Synchronously stop a session. */
	precision_clock_capture_stop_t stop;
	/** Read the latest published sample. */
	precision_clock_capture_get_latest_t get_latest;
};

/** @} */

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_ZEPHYR_PRECISION_TIMING_PRECISION_CLOCK_CAPTURE_H_ */
