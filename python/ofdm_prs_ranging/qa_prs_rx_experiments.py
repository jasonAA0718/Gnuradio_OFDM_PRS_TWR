#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later

import binascii
import time

import numpy as np
import pmt
from gnuradio import blocks, gr, gr_unittest, ofdm_prs_ranging as prs

import qa_prs_zc_frame_sync as sync_qa


FS = 30e6
FFT = 512
CP = 64
SYMBOLS = prs.PHY_PRS_SYMBOLS
FREQUENCIES = np.fft.fftfreq(FFT)
DATA = np.arange(3, FFT, 4)
ORDERED = np.fft.fftshift(np.arange(FFT))
PILOTS = ORDERED[ORDERED % 4 != 3]
CONTROL = 1  # Default TX frame is a POLL with other control fields zero.
CRC = binascii.crc_hqx(CONTROL.to_bytes(8, "little"), 0xffff)
TX_BITS = np.array([(CONTROL | (CRC << 64)) >> bit & 1 for bit in range(80)])


def get(message, key):
    return pmt.dict_ref(pmt.car(message), pmt.intern(key), pmt.PMT_NIL)


def vector(message):
    return np.asarray(pmt.c32vector_elements(pmt.cdr(message)))


def pdu(samples):
    samples = np.asarray(samples, dtype=np.complex64).ravel()
    return pmt.cons(pmt.make_dict(), pmt.init_c32vector(samples.size, samples))


def noise(rng, shape, rms):
    return rms / np.sqrt(2) * (rng.standard_normal(shape) + 1j * rng.standard_normal(shape))


class qa_prs_rx_experiments(gr_unittest.TestCase):
    def setUp(self):
        tx = prs.prs_timed_burst_source(FS, attach_tx_time=False)
        self.frame = np.asarray(tx.frame_samples(), dtype=np.complex64)
        self.fixture = sync_qa.qa_prs_zc_frame_sync()
        self.fixture.FS = FS
        self.prs_start = self.fixture.coarse_rel + self.fixture.NZ
        self.prs_end = self.prs_start + SYMBOLS * (FFT + CP)
        useful = self.frame[self.prs_start:self.prs_end].reshape(SYMBOLS, FFT + CP)[:, CP:]
        grid = np.fft.fft(useful, axis=1)
        self.grid = grid / np.abs(grid[:, 0, None])

    def run_cases(self, cases, configs, sync_input=False, guard_band=False):
        tb = gr.top_block()
        branches = []
        for ordered, exclude_dc, pre_fft in configs:
            channel = prs.prs_channel_estimator(FS, ordered, exclude_dc, guard_band)
            phase = prs.prs_phase_slope_estimator(FS, 1.0)
            outputs = {key: blocks.message_debug() for key in ("pilot", "data", "fine")}
            tb.msg_connect(channel, "channel_out", phase, "channel_in")
            tb.msg_connect(channel, "channel_out", outputs["pilot"], "store")
            tb.msg_connect(channel, "data_diagnostics_out", outputs["data"], "store")
            tb.msg_connect(phase, "measurement_out", outputs["fine"], "store")
            ingress, port = channel, "symbols_in"
            if sync_input:
                sync = prs.prs_zc_frame_sync(FS, 0.15, 0.35, False, 0, pre_fft)
                fft = prs.prs_fft_receiver(FS)
                outputs["raw"] = blocks.message_debug()
                tb.msg_connect(sync, "synchronized_frame_out", outputs["raw"], "store")
                tb.msg_connect(sync, "synchronized_frame_out", fft, "frame_in")
                tb.msg_connect(fft, "symbols_out", channel, "symbols_in")
                ingress, port = sync, "candidate_in"
            branches.append((ingress, port, outputs))
        tb.start()
        try:
            for message in cases:
                for ingress, port, _ in branches:
                    ingress.to_basic_block()._post(pmt.intern(port), message)
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                if all(sink.num_messages() == len(cases) for _, _, outputs in branches
                       for sink in outputs.values()):
                    break
                time.sleep(0.001)
        finally:
            tb.stop()
            tb.wait()
        result = []
        for _, _, outputs in branches:
            for sink in outputs.values():
                self.assertEqual(sink.num_messages(), len(cases))
            result.append({key: [sink.get_message(i) for i in range(len(cases))]
                           for key, sink in outputs.items()})
        return result

    @staticmethod
    def metrics(outputs, truth, delay, pilots=PILOTS, align_phase=False):
        pilot_h = np.asarray([vector(msg) for msg in outputs["pilot"]])
        data_h = np.asarray([vector(msg) for msg in outputs["data"]])
        ref = truth[pilots]
        if align_phase:
            phase = np.angle(np.sum(pilot_h * np.conj(ref), axis=1, keepdims=True))
            rotation = np.exp(-1j * phase)
            pilot_h *= rotation
            data_h *= rotation
        bits = np.asarray([pmt.u8vector_elements(get(msg, "decoded_bits"))
                           for msg in outputs["data"]])
        delay_error = np.array([pmt.to_double(get(msg, "fine_delay_samples")) - delay
                                for msg in outputs["fine"]])
        metrics = dict(
            pilot_mse=np.mean(np.abs(pilot_h - ref) ** 2),
            data_mse=np.mean(np.abs(data_h - truth[DATA]) ** 2),
            ber=np.mean(bits != TX_BITS),
            crc=np.mean([pmt.to_bool(get(msg, "frame_id_valid")) for msg in outputs["data"]]),
            bias=np.mean(delay_error),
            rmse=np.sqrt(np.mean(delay_error ** 2)),
        )
        return {key: float(value) for key, value in metrics.items()}

    def test_frequency_interpolation(self):
        rng = np.random.default_rng(133001)
        # Two paths inside the CP give a nonzero channel slope through DC.
        truth = 1 + 0.6 * np.exp(-2j * np.pi * 16 * FREQUENCIES)
        cases = [pdu(np.fft.fftshift(self.grid * truth + noise(rng, self.grid.shape, 0.02),
                                   axes=1)) for _ in range(32)]
        baseline, updated = self.run_cases(cases, [(False, False, False), (True, False, False)])
        before, after = (self.metrics(result, truth, 0.0) for result in (baseline, updated))
        print("INTERPOLATION", before, after, flush=True)
        self.assertLess(after["data_mse"], before["data_mse"])
        for result, interpolate_511 in ((baseline, False), (updated, True)):
            crc = self.metrics(result, truth, 0.0)["crc"]
            self.assertEqual(crc, 1.0)
            h = dict(zip(PILOTS, vector(result["pilot"][0])))
            channel = vector(result["data"][0])
            expected_511 = (h[510] + h[0]) / 2 if interpolate_511 else h[510]
            self.assertAlmostEqual(channel[255 // 4], (h[254] + h[256]) / 2, places=6)
            self.assertAlmostEqual(channel[511 // 4], expected_511, places=6)

    def test_dc_exclusion(self):
        rng = np.random.default_rng(133002)
        delay = 0.30
        truth = np.exp(-2j * np.pi * FREQUENCIES * delay)
        time_grid = np.fft.ifft(self.grid * truth, axis=1)
        for name in ("AWGN", "DC offset", "near-DC LO leakage"):
            cases = []
            for _ in range(32):
                samples = time_grid + noise(rng, time_grid.shape, 0.015)
                if name == "DC offset":
                    samples += 0.18 * np.exp(1j * rng.uniform(-np.pi, np.pi))
                if name == "near-DC LO leakage":
                    indices = np.arange(FFT)[None, :] + np.arange(SYMBOLS)[:, None] * (FFT + CP)
                    samples += 0.10 * np.exp(2j * np.pi * 3500 * indices / FS
                                             + 1j * rng.uniform(-np.pi, np.pi))
                cases.append(pdu(np.fft.fftshift(np.fft.fft(samples, axis=1), axes=1)))
            baseline, updated = self.run_cases(cases, [(True, False, False), (True, True, False)])
            before = self.metrics(baseline, truth, delay)
            after = self.metrics(updated, truth, delay, PILOTS[PILOTS != 0])
            shared_mse = np.mean(np.abs(np.asarray([vector(msg) for msg in baseline["pilot"]])
                                        [:, PILOTS != 0] - truth[PILOTS[PILOTS != 0]]) ** 2)
            print("DC", name, before, after, "baseline_shared_pilot_mse", shared_mse, flush=True)
            self.assertEqual(pmt.to_long(get(updated["pilot"][0], "channel_bins")), 383)
            self.assertEqual(vector(updated["pilot"][0]).size, 383)
            if name == "AWGN":
                self.assertLess(abs(after["bias"]), 0.01)
                self.assertEqual(after["crc"], 1)
            else:
                self.assertLess(after["rmse"], before["rmse"])
                self.assertLess(after["pilot_mse"], shared_mse)
                self.assertGreaterEqual(after["crc"], before["crc"])

    def test_guard_band_profile(self):
        # Paired trials at equal transmitted burst energy. PAPR uses PRS with CP.
        prs_slice = slice(self.prs_start, self.prs_end)
        reference = self.frame[prs_slice]
        reference_energy = np.vdot(reference, reference).real
        template, _, _, _ = self.fixture._candidate()
        delay = 0.25
        for guard in (False, True):
            tx = prs.prs_timed_burst_source(FS, attach_tx_time=False, guard_band=guard)
            frame = np.array(tx.frame_samples(), dtype=np.complex128)
            np.testing.assert_array_equal(frame[:self.prs_start], self.frame[:self.prs_start])
            np.testing.assert_array_equal(frame[self.prs_end:], self.frame[self.prs_end:])
            section = frame[prs_slice]
            section *= np.sqrt(reference_energy / np.vdot(section, section).real)
            self.assertAlmostEqual(np.vdot(section, section).real / reference_energy, 1.0)
            power = np.abs(section) ** 2
            papr = 10 * np.log10(power.max() / power.mean())
            grid = np.fft.fft(section.reshape(SYMBOLS, FFT + CP)[:, CP:], axis=1)
            nulls = abs(FREQUENCIES * FS) > 14e6
            if guard:
                self.assertLess(np.abs(grid[:, nulls]).max(), 1e-5)
                moved = np.array([-159, -119, -79, -39, 21, 61, 101, 141, 181])
                data_bins = DATA.copy()
                data_bins[59:68] = moved % FFT
                np.testing.assert_allclose(grid[:, data_bins] / abs(grid[:, 0, None]),
                                           self.grid[:, DATA], atol=1e-5)
            padded = np.pad(frame, 100)
            frequency = np.fft.fftfreq(len(padded))
            spectrum = np.fft.fft(padded) * np.exp(-2j * np.pi * frequency * delay)
            for scenario, cfo, echo in (("AWGN", 0, 0), ("CFO", 20000, 0),
                                        ("selective", 0, 0.55)):
                rng = np.random.default_rng(133028)
                response = 1 + echo * np.exp(-2j * np.pi * frequency * 7)
                received = np.fft.ifft(spectrum * response)
                received *= np.exp(2j * np.pi * cfo * np.arange(len(received)) / FS)
                cases = []
                for _ in range(24):
                    noisy = received + noise(rng, received.shape, 0.10)
                    cases.append(pmt.cons(pmt.car(template), pmt.cdr(pdu(noisy))))
                result, = self.run_cases(cases, [(False, False, True)], True, guard)
                valid = [pmt.to_bool(get(msg, "frame_id_valid")) for msg in result["fine"]]
                bits = np.array([pmt.u8vector_elements(get(msg, "decoded_bits"))
                                 for msg in result["data"]])
                errors = np.array([pmt.to_double(get(msg, "fine_delay_samples")) - delay
                                   for msg in result["fine"]])
                residual = [pmt.to_double(get(msg, "phase_residual")) for msg in result["fine"]]
                print(f"guard={guard} {scenario} CRC={np.mean(valid):.4f} "
                      f"BER={np.mean(bits != TX_BITS):.5f} bias={errors.mean():.5f} "
                      f"RMSE={np.sqrt(np.mean(errors**2)):.5f} "
                      f"phaseRMS={np.mean(residual):.5f} PAPR={papr:.3f}", flush=True)
                self.assertEqual(vector(result["pilot"][0]).size, 349 if guard else 384)
                self.assertTrue(np.isfinite(errors).all())
                self.assertTrue(all(valid))

    def test_responder_pre_fft_cfo(self):
        rng = np.random.default_rng(133003)
        delay = 0.30
        multipath = 0.92 + 0.08 * np.exp(-4j * np.pi * FREQUENCIES)
        truth = multipath * np.exp(-2j * np.pi * FREQUENCIES * delay)
        useful = np.fft.ifft(self.grid * truth, axis=1)
        frame = self.frame.copy()
        frame[self.prs_start:self.prs_end] = np.concatenate((useful[:, -CP:], useful), axis=1).ravel()
        template, _, _, _ = self.fixture._candidate()
        counts = (0, -5000, 5000, -10000, 10000, -20000, 20000)
        for cfo in counts:
            cases, raw_frames = [], []
            for _ in range(24):
                padded = np.pad(frame, 100)
                padded = padded * np.exp(2j * np.pi * cfo * np.arange(len(padded)) / FS)
                padded = (padded + noise(rng, padded.shape, 0.020)).astype(np.complex64)
                cases.append(pmt.cons(pmt.car(template), pmt.cdr(pdu(padded))))
                raw_frames.append(padded[100:-100])
            baseline, updated = self.run_cases(cases, [(False, False, False), (False, False, True)],
                                               sync_input=True)
            before, after = (self.metrics(result, truth, delay, align_phase=True)
                             for result in (baseline, updated))
            print("CFO", cfo, before, after, flush=True)
            for index, raw in enumerate(updated["raw"]):
                np.testing.assert_array_equal(vector(raw), raw_frames[index])
                self.assertTrue(pmt.equal(get(raw, "rx_time"), get(baseline["raw"][index], "rx_time")))
                self.assertAlmostEqual(pmt.to_double(get(updated["pilot"][index], "pre_fft_cfo_hz")),
                                       cfo, delta=150)
            self.assertGreaterEqual(after["crc"], before["crc"])
            if abs(cfo) == 20000:
                self.assertLess(after["pilot_mse"], before["pilot_mse"])
                self.assertLess(after["rmse"], before["rmse"])


if __name__ == "__main__":
    gr_unittest.run(qa_prs_rx_experiments)
