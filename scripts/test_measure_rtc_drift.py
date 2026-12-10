#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
import math
import unittest
from datetime import datetime, timezone
from unittest.mock import patch

import measure_rtc_drift as drift


class DriftTests(unittest.TestCase):
    def test_signed_rate_bounds_include_known_rate(self):
        for ppm in (-18, 0, 24):
            with self.subTest(ppm=ppm):
                start, rtc_start = 1_800_000_000, 1_800_000_100
                elapsed = 86400 / (1 + ppm / 1e6)
                first = drift.Tick(rtc_start, start - .01, start + .03)
                last = drift.Tick(rtc_start + 86400, start + elapsed - .04, start + elapsed + .01)
                estimate, lower, upper = drift.rate(first, last)
                self.assertLessEqual(lower, ppm)
                self.assertGreaterEqual(upper, ppm)
                self.assertAlmostEqual(estimate, ppm, delta=.4)

    def test_polling_brackets_second_edge_across_midnight(self):
        now = datetime(2026, 12, 8, 23, 59, 59, tzinfo=timezone.utc).timestamp()
        phase = .317

        def advance(seconds):
            nonlocal now
            now += seconds

        def query(link, payload):
            self.assertEqual(payload, "ZZUT")
            advance(.004)
            value = math.floor(now + phase)
            advance(.009)
            return datetime.fromtimestamp(value, timezone.utc)

        with (patch.object(drift.time, "time", lambda: now),
              patch.object(drift.time, "monotonic", lambda: now),
              patch.object(drift.time, "sleep", advance),
              patch.object(drift, "command", query)):
            tick = drift.observe(None)
        self.assertLessEqual(tick.earliest, tick.rtc - phase)
        self.assertLessEqual(tick.rtc - phase, tick.latest)
        self.assertLess(tick.error, .04)

    def test_nonchronological_ticks_rejected(self):
        with self.assertRaises(ValueError):
            drift.rate(drift.Tick(99, 99., 99.02), drift.Tick(5, 120., 120.02))


if __name__ == "__main__":
    unittest.main()
