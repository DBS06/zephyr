.. SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
.. SPDX-License-Identifier: Apache-2.0

.. zephyr:code-sample:: pps-in
   :name: PTP PPS input
   :relevant-api: ptp precision_clock precision_clock_capture

   Timestamp an external one-pulse-per-second (PPS) signal with an Ethernet PTP hardware clock.

Overview
********

The sample starts continuous rising-edge capture on channel 0 of the first
Ethernet interface's PTP hardware clock (PHC). It does not wait for PTP lock.
To synchronize the PHC, use a PTP time-transmitter with IEEE 802.3 Layer-2
transport and peer-to-peer delay measurement. The board runs a receiver-only
ordinary clock. The PPS input does not steer the clock or generate an output.

Wiring
******

Connect the signal source and :zephyr:board:`nucleo_h563zi` to a common ground.
Connect a 3.3 V pulse source to PA0 using either of these connectors (see ST
user manual UM3115):

* Zio D32, CN10 pin 29: set SB73 ON, SB54 ON and SB59 OFF, with B1 on PC13.
* ST Morpho CN11 pin 28.

The board overlay reserves all of TIM2 for the PHC. Do not enable a counter,
PWM or encoder on that timer. PA0 drives TIM2_CH1, which starts TIM2 in
one-pulse mode on each selected edge. The counter enable signal drives
TIM2_TRGO high for about 1 microsecond. The timer then stops and is ready
for another edge without software intervention, even in continuous capture
mode. Edges must be separated by more than this pulse plus resynchronization
time (a 48 kHz stream has about 20.83 microseconds between edges).
The Ethernet MAC synchronizes the trigger on auxiliary input 0 and latches
the PHC time in its auxiliary FIFO.

TIM2 stops in the STM32H563 Stop mode. With system power management enabled,
the driver prevents entry into Stop mode while capture is armed. A single-shot
capture releases this constraint on the first valid edge, even if the caller
has not yet released the channel.

Building and running
********************

.. zephyr-app-commands::
   :zephyr-app: samples/net/pps_in
   :board: nucleo_h563zi/stm32h563xx
   :goals: build flash
   :compact:

Watch the serial console for the capture start message before enabling the
source. The main thread polls :c:func:`precision_clock_capture_get_latest`
every 250 ms and reports the first sample and changes in sequence or loss.
For example:

.. code-block:: console

   channel=0 sequence=1 timestamp_ns=12500000000 lost_at_least=0

``timestamp_ns`` is the PHC time in nanoseconds at the synchronized MAC
trigger, including timer and clock-crossing delay. It is not the interrupt
or polling time, nor necessarily UTC. Before synchronization the PHC runs
freely, and clock corrections can change the spacing or order of timestamps.

``sequence`` counts published edges starting at 1 per session and wraps
modulo 2^32. Polling returns only the latest sample, so sequence gaps do not
indicate lost inputs. ``lost_at_least`` reports ``lost_count``, a saturating
lower bound on detected losses. One FIFO overrun indication can represent
multiple misses, and edges during timer dead time may go undetected.

Clients that need every frame of a 48 kHz stream should register a short,
bounded, nonblocking capture callback instead of polling at 4 Hz. The callback
runs in the normal Ethernet ISR, not a zero-latency interrupt. Copy any needed
sample data before returning and keep logging out of the ISR.

Hardware acceptance
*******************

Use an authorized board with ST-LINK, a serial console and an independently
counted signal source. A successful build does not verify the physical path.

#. With PA0 undriven, run the board test in
   :zephyr_file:`tests/drivers/ethernet/stm32_ptp_capture`. Then flash the
   sample and connect the source as described above.
#. Supply ten rising edges at 1 Hz. Expect ten consecutive sequences with no
   duplicates, approximately one second between timestamps in the absence of
   clock corrections, and zero reported losses. Disconnect the source and
   check that no new sample appears.
#. Rebuild with ``PRECISION_CLOCK_CAPTURE_FALLING_EDGE`` instead of
   ``PRECISION_CLOCK_CAPTURE_RISING_EDGE`` in ``src/main.c``. For pulses of
   known high time, compare both phases against the same PHC reference. The
   falling edge should be later by the pulse width.
#. Restore rising-edge capture and start a fresh session. Gate exactly 480,000
   rising edges at 48 kHz over 10 seconds. After the next poll, expect
   ``sequence=480000`` and ``lost_at_least=0``. Compare with the independent
   source count even when the reported loss is zero.
#. Repeat under Ethernet and PTP traffic. Measure trigger delay and jitter
   against a known reference.
