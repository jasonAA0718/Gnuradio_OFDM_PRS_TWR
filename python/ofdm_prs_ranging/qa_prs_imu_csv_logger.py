#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""QA tests for 7-column IMU fusion CSV logger, covariance mapping, and GPST TOW."""
import csv
import math
from pathlib import Path
import sys
import tempfile
import time

import pmt
from gnuradio import blocks, gr, gr_unittest, ofdm_prs_ranging as prs

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "tools" / "anchor_survey_gui_bundle"))
from survey_llh_to_enu import llh_to_ecef, ecef_to_enu  # noqa: E402


# Asymmetric geometry around target (0, 0, 1.5):
# A_EE = 3.28, A_EN = 0.0, A_NN = 0.72 -> North std > East std
ASYM_ANCHORS = [
    [-100.0, 0.0, 1.5],
    [100.0, 0.0, 1.5],
    [-80.0, 60.0, 1.5],
    [80.0, 60.0, 1.5],
]
TARGET_ENU = [0.0, 0.0, 1.5]
ORIGIN_LLH = (24.786712345, 120.996812345, 85.432)


def make_epoch(ranges, rx_times_split, poll_id=1, seq=1):
    n = len(ranges)
    measurements = pmt.make_vector(n, pmt.PMT_NIL)
    timestamps = []
    for idx, (sec, frac) in enumerate(rx_times_split):
        meas = pmt.make_dict()
        meas = pmt.dict_add(
            meas,
            pmt.intern("rx_time"),
            pmt.make_tuple(pmt.from_uint64(sec), pmt.from_double(frac)),
        )
        pmt.vector_set(measurements, idx, meas)
        timestamps.append(float(sec) + frac)

    meta = pmt.make_dict()
    meta = pmt.dict_add(meta, pmt.intern("poll_id"), pmt.from_uint64(poll_id))
    meta = pmt.dict_add(meta, pmt.intern("cycle_sequence"), pmt.from_uint64(seq))
    meta = pmt.dict_add(meta, pmt.intern("completion_reason"), pmt.intern("WINDOWS_EXPIRED"))
    meta = pmt.dict_add(
        meta, pmt.intern("observed_anchor_ids"), pmt.init_u32vector(n, list(range(n)))
    )
    meta = pmt.dict_add(meta, pmt.intern("integer_ranges_m"), pmt.init_f64vector(n, ranges))
    meta = pmt.dict_add(meta, pmt.intern("corrected_ranges_m"), pmt.init_f64vector(n, ranges))
    meta = pmt.dict_add(
        meta, pmt.intern("fine_correction_valid_flags"), pmt.init_u8vector(n, [1] * n)
    )
    meta = pmt.dict_add(meta, pmt.intern("measurements"), measurements)
    meta = pmt.dict_add(
        meta, pmt.intern("measurement_timestamps"), pmt.init_f64vector(n, timestamps)
    )
    return pmt.cons(meta, pmt.PMT_NIL)


class qa_prs_imu_csv_logger(gr_unittest.TestCase):
    def setUp(self):
        self.tb = gr.top_block()
        self.running = False
        self.temp = tempfile.TemporaryDirectory(prefix="prs_imu_csv_")
        self.csv_path = Path(self.temp.name) / "imu_positions.csv"

    def tearDown(self):
        if self.running:
            self.tb.stop()
            self.tb.wait()
        self.temp.cleanup()

    def wait_for(self, condition):
        deadline = time.monotonic() + 3.0
        while not condition() and time.monotonic() < deadline:
            time.sleep(0.005)
        self.assertTrue(condition())

    def test_end_to_end_imu_csv_format_covariance_and_gpst_rollover(self):
        # GPS Week 2400 Sunday 00:00:00 UTC = 315964800 + 2400 * 604800
        # Boot at Saturday 23:59:40.000 UTC -> GPST TOW = 604798.000 (with +18 s leap)
        sat_235940_utc = 315964800 + 2400 * 604800 + (604800 - 20)

        solver = prs.prs_position_solver(
            [0, 1, 2, 3], ASYM_ANCHORS, TARGET_ENU[2], min_range_std_m=0.15
        )
        imu_logger = prs.prs_imu_csv_logger(
            str(self.csv_path),
            ORIGIN_LLH[0],
            ORIGIN_LLH[1],
            ORIGIN_LLH[2],
            sat_235940_utc,
            0.0,
            18,
            5.0,
            False,
        )
        debug = blocks.message_debug()
        self.tb.msg_connect(solver, "position_out", imu_logger, "position_in")
        self.tb.msg_connect(solver, "position_out", debug, "store")
        self.tb.start()
        self.running = True

        true_ranges = [math.dist(TARGET_ENU, a) for a in ASYM_ANCHORS]

        # Epoch 1: Zero residual, mean T4 = 1.500 s -> GPST TOW = 604799.500
        solver.to_basic_block()._post(
            pmt.intern("epoch_in"),
            make_epoch(
                true_ranges,
                [(1, 0.480), (1, 0.490), (1, 0.510), (1, 0.520)],
                poll_id=10,
                seq=1,
            ),
        )
        # Epoch 2: Noisy residual (+0.4, -0.4, 0, 0 -> sigma_r = 0.4 m),
        # mean T4 = 2.125 s -> crosses 604800 -> GPST TOW = 0.125!
        noisy_ranges = [
            true_ranges[0] + 0.4,
            true_ranges[1] - 0.4,
            true_ranges[2],
            true_ranges[3],
        ]
        solver.to_basic_block()._post(
            pmt.intern("epoch_in"),
            make_epoch(
                noisy_ranges,
                [(2, 0.110), (2, 0.120), (2, 0.130), (2, 0.140)],
                poll_id=11,
                seq=2,
            ),
        )

        self.wait_for(
            lambda: debug.num_messages() == 2
            and len(self.csv_path.read_text().splitlines()) == 3
        )

        lines = self.csv_path.read_text().splitlines()
        self.assertEqual(lines[0], "time,lat,lon,elevation,posstdN,posstdE,posstdD")

        with self.csv_path.open(newline="") as fp:
            rows = list(csv.DictReader(fp))
        self.assertEqual(len(rows), 2)

        # Verify Epoch 1: TOW = 604799.500, floor sigma_r = 0.15 m
        r0 = rows[0]
        self.assertEqual(r0["time"], "604799.500")
        self.assertEqual(r0["posstdD"], "5.00000")
        expected_std_n_0 = 0.15 / math.sqrt(0.72)
        expected_std_e_0 = 0.15 / math.sqrt(3.28)
        self.assertAlmostEqual(float(r0["posstdN"]), expected_std_n_0, places=5)
        self.assertAlmostEqual(float(r0["posstdE"]), expected_std_e_0, places=5)
        self.assertGreater(float(r0["posstdN"]), float(r0["posstdE"]))

        # Verify WGS84 roundtrip against survey_llh_to_enu (< 1e-3 m after %.3f elevation rounding)
        origin_ecef = llh_to_ecef(*ORIGIN_LLH)
        fix_ecef = llh_to_ecef(
            float(r0["lat"]), float(r0["lon"]), float(r0["elevation"])
        )
        enu_back = ecef_to_enu(fix_ecef, origin_ecef, ORIGIN_LLH[0], ORIGIN_LLH[1])
        self.assertAlmostEqual(enu_back[0], TARGET_ENU[0], delta=1e-3)
        self.assertAlmostEqual(enu_back[1], TARGET_ENU[1], delta=1e-3)
        self.assertAlmostEqual(enu_back[2], TARGET_ENU[2], delta=1e-3)

        # Verify Epoch 2: TOW rolled over to 0.125, apost sigma_r ~ 0.4 m
        r1 = rows[1]
        self.assertEqual(r1["time"], "0.125")
        self.assertGreater(float(r1["posstdN"]), float(r0["posstdN"]))
        self.assertGreater(float(r1["posstdE"]), float(r0["posstdE"]))


if __name__ == "__main__":
    gr_unittest.run(qa_prs_imu_csv_logger)
