#!/usr/bin/env python3
"""Idealized instruction-level checks for the capture PIO bit loop.

This model assumes a 150 MHz SM clock, equal CS/clock input latency, and an
ideal SPI clock. It does not model metastability, unequal pad delays, data
setup/hold time, FIFO stalls, or the real chip's waveform. Board measurements remain
necessary. Times are in 1/32 SM-clock units.
"""
import unittest


def capture(period, phase, frame_bits, extra_units=0, low_units=None):
    """Execute the WAIT/JMP/IN loop with one instruction per SM cycle."""
    start = 20 * 32 + phase
    state = "frame"
    sampled = []
    time = 0
    if low_units is None:
        low_units = period // 2
    for _ in range(2000):
        relative = time - start
        selected = 0 <= relative < frame_bits * period + extra_units
        clock_high = selected and relative % period >= low_units
        if state == "frame":               # wait 0 gpio CS
            if selected:
                state = "set"
        elif state == "set":              # set x, 31
            state = "low"
        elif state == "low":              # wait 0 gpio CLK
            if not clock_high:
                state = "check_low"
        elif state == "check_low":        # jmp pin badframe
            state = "high" if selected else "badframe"
        elif state == "high":             # wait 1 gpio CLK
            if clock_high:
                state = "check_high"
        elif state == "check_high":       # jmp pin badframe
            state = "sample" if selected else "badframe"
        elif state == "sample":           # in pins, 1
            sampled.append((relative // period, clock_high))
            state = "loop"
        elif state == "loop":             # jmp x-- bitloop
            state = "push" if len(sampled) == 32 else "low"
        elif state in ("push", "badframe"):
            return state, sampled
        time += 32
    return "timeout", sampled


class CaptureTiming(unittest.TestCase):
    def test_ideal_full_frame_for_every_subcycle_phase(self):
        for period in (250, 500):  # 19.2 MHz and 9.6 MHz at 150 MHz
            for phase in range(32):
                with self.subTest(period=period, phase=phase):
                    result, bits = capture(period, phase, 32)
                    self.assertEqual(result, "push")
                    self.assertEqual(bits, [(index, True) for index in range(32)])

    def test_ideal_wfm_pulse_width_range(self):
        # Both low and high last at least 100/32 MCU cycles in this sweep.
        # This is a model constraint, not a guaranteed electrical tolerance.
        for low_units in range(100, 151):
            for phase in range(32):
                with self.subTest(low_units=low_units, phase=phase):
                    result, bits = capture(250, phase, 32, low_units=low_units)
                    self.assertEqual(result, "push")
                    self.assertEqual(bits, [(index, True) for index in range(32)])

    def test_early_chip_select_does_not_publish_a_short_frame(self):
        for period in (250, 500):
            for bit_count in (1, 7, 16, 24, 31):
                for phase in range(32):
                    with self.subTest(period=period, bits=bit_count, phase=phase):
                        result, _ = capture(period, phase, bit_count)
                        self.assertEqual(result, "badframe")

    def test_clock_stopping_while_waiting_high_requires_progress_watchdog(self):
        # CS can rise after the low-phase CS check while the clock stays low.
        # The PIO cannot check CS during WAIT; it stalls until capture's
        # separate no-progress watchdog stops and restarts the stream.
        result, bits = capture(250, 0, 7, extra_units=70)
        self.assertEqual(result, "timeout")
        self.assertEqual(bits, [(index, True) for index in range(7)])


if __name__ == "__main__":
    unittest.main()
