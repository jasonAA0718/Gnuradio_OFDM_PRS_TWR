#!/usr/bin/env python3
# -*- coding: utf-8 -*-

#
# SPDX-License-Identifier: GPL-3.0
#
# GNU Radio Python Flow Graph
# Title: PRS Four-Anchor Initiator
# Description: OFDM PRS SS-RTT initiator
# GNU Radio version: 3.10.11.0

from gnuradio import blocks
import pmt
from gnuradio import gr
from gnuradio.filter import firdes
from gnuradio.fft import window
import sys
import signal
from argparse import ArgumentParser
from gnuradio.eng_arg import eng_float, intx
from gnuradio import eng_notation
from gnuradio import ofdm_prs_ranging
from gnuradio import uhd
import time
import sys; sys.path.insert(0, "/home/cnsl/Desktop/gr-ofdm_prs_ranging/tools"); from anchor_csv_loader import load_anchor_config, load_enu_origin
import threading




class prs_ssrtt_initiator_complete_epoch(gr.top_block):

    def __init__(self):
        gr.top_block.__init__(self, "PRS Four-Anchor Initiator", catch_exceptions=True)
        self.flowgraph_started = threading.Event()

        ##################################################
        # Variables
        ##################################################
        self.anchor_config = anchor_config = load_anchor_config("/home/cnsl/Desktop/gr-ofdm_prs_ranging/tools/anchors_enu.csv")
        self.enu_origin = enu_origin = load_enu_origin("/home/cnsl/Desktop/gr-ofdm_prs_ranging/tools/anchors_enu.csv")
        self.use_external_pps = use_external_pps = False
        self.gps_leap_seconds = gps_leap_seconds = 18
        self.fixed_height_std_m = fixed_height_std_m = 5.0
        self.min_range_std_m = min_range_std_m = 0.15
        self.imu_log = imu_log = "/home/cnsl/Desktop/gr-ofdm_prs_ranging/examples/CSV/complete_epoch_imu_positions.csv"
        self.tx_gain = tx_gain = 66
        self.time_delays = time_delays = [0.044, 0.051, 0.067]
        self.samp_rate = samp_rate = 30000000
        self.rx_gain = rx_gain = 50
        self.receive_late_s = receive_late_s = 0.003
        self.receive_early_s = receive_early_s = 0.0002
        self.processing_grace_s = processing_grace_s = 0.1
        self.obs_log = obs_log = "/home/cnsl/Desktop/gr-ofdm_prs_ranging/examples/CSV/complete_epoch_measurements.csv"
        self.center_freq = center_freq = 1330e6
        self.anchor_ids = anchor_ids = anchor_config[0]

        ##################################################
        # Blocks
        ##################################################

        self.uhd_usrp_source_0_0 = uhd.usrp_source(
            ",".join(("serial=34D056F", "recv_buff_size=25000000,num_recv_frames=1024")),
            uhd.stream_args(
                cpu_format="fc32",
                args='',
                channels=list(range(0,1)),
            ),
        )
        self.uhd_usrp_source_0_0.set_subdev_spec('A:A', 0)
        self.uhd_usrp_source_0_0.set_samp_rate(samp_rate)
        # Single UHD Zero-Epoch clock alignment is performed in snipfcn_snippet_uhd_utc_sync

        self.uhd_usrp_source_0_0.set_center_freq(center_freq, 0)
        self.uhd_usrp_source_0_0.set_antenna("TX/RX", 0)
        self.uhd_usrp_source_0_0.set_bandwidth(samp_rate, 0)
        self.uhd_usrp_source_0_0.set_gain(rx_gain, 0)
        self.uhd_usrp_source_0_0.set_min_output_buffer(1048576)
        self.uhd_usrp_sink_0 = uhd.usrp_sink(
            ",".join(("serial=34D056F", '')),
            uhd.stream_args(
                cpu_format="fc32",
                args='',
                channels=list(range(0,1)),
            ),
            "",
        )
        self.uhd_usrp_sink_0.set_subdev_spec('A:A', 0)
        self.uhd_usrp_sink_0.set_samp_rate(samp_rate)
        # Shares motherboard timekeeper with uhd_usrp_source_0_0; do not reset twice

        self.uhd_usrp_sink_0.set_center_freq(center_freq, 0)
        self.uhd_usrp_sink_0.set_antenna("TX/RX", 0)
        self.uhd_usrp_sink_0.set_bandwidth(samp_rate, 0)
        self.uhd_usrp_sink_0.set_gain(tx_gain, 0)
        self.uhd_usrp_sink_0.set_min_output_buffer(1048576)
        self.prs_ssrtt_solver_0 = ofdm_prs_ranging.prs_ssrtt_solver(samp_rate)
        self.prs_source = ofdm_prs_ranging.prs_timed_burst_source(samp_rate, 0.001, 0.1, 0.7, 1, True, True)
        self.prs_rx_timekeeper_0 = ofdm_prs_ranging.prs_rx_timekeeper(samp_rate, 0.1)
        self.prs_position_csv_logger_0 = ofdm_prs_ranging.prs_position_csv_logger("/home/cnsl/Desktop/gr-ofdm_prs_ranging/examples/CSV/complete_epoch_positions.csv", True)
        self.prs_imu_csv_logger_0 = ofdm_prs_ranging.prs_imu_csv_logger(
            imu_log,
            enu_origin[0],
            enu_origin[1],
            enu_origin[2],
            0,
            0.0,
            gps_leap_seconds,
            fixed_height_std_m,
            True,
        )
        self.prs_phase_slope_estimator_0 = ofdm_prs_ranging.prs_phase_slope_estimator(samp_rate, 1.0)
        self.prs_multi_anchor_cycle_0 = ofdm_prs_ranging.prs_multi_anchor_cycle(samp_rate, anchor_ids, time_delays, receive_early_s, receive_late_s, processing_grace_s, 5.0)
        self.prs_frame_detector_0_0 = ofdm_prs_ranging.prs_fft_zc_frame_detector(samp_rate, 0.2, 10000, 1, 1, 1, 0.0, 0.00166, 0.0077, 0.5, 4096, 512, (4096-512), True)
        self.prs_fft_receiver_0 = ofdm_prs_ranging.prs_fft_receiver(samp_rate)
        self.prs_csv_logger_0 = ofdm_prs_ranging.prs_csv_logger(obs_log, 1)
        self.prs_channel_estimator_0 = ofdm_prs_ranging.prs_channel_estimator(samp_rate, False, False, True)
        self.prs_acquisition_logger_0 = ofdm_prs_ranging.prs_acquisition_logger("/home/cnsl/Desktop/gr-ofdm_prs_ranging/examples/CSV/complete_epoch_acquisition.csv", "initiator", 1)
        self.ofdm_prs_ranging_prs_position_solver_0 = ofdm_prs_ranging.prs_position_solver(
            anchor_config[0],
            anchor_config[1],
            anchor_config[2] if anchor_config[2] is not None else 0.0,
            min_range_std_m,
        )
        self.blocks_message_strobe_0 = blocks.message_strobe(pmt.PMT_T, 400)


        ##################################################
        # Connections
        ##################################################
        self.msg_connect((self.blocks_message_strobe_0, 'strobe'), (self.prs_rx_timekeeper_0, 'trigger_in'))
        self.msg_connect((self.ofdm_prs_ranging_prs_position_solver_0, 'diagnostic_out'), (self.prs_position_csv_logger_0, 'diagnostic_in'))
        self.msg_connect((self.ofdm_prs_ranging_prs_position_solver_0, 'position_out'), (self.prs_position_csv_logger_0, 'position_in'))
        self.msg_connect((self.ofdm_prs_ranging_prs_position_solver_0, 'position_out'), (self.prs_imu_csv_logger_0, 'position_in'))
        self.msg_connect((self.prs_channel_estimator_0, 'event_out'), (self.prs_acquisition_logger_0, 'frame_in'))
        self.msg_connect((self.prs_channel_estimator_0, 'channel_out'), (self.prs_phase_slope_estimator_0, 'channel_in'))
        self.msg_connect((self.prs_fft_receiver_0, 'symbols_out'), (self.prs_channel_estimator_0, 'symbols_in'))
        self.msg_connect((self.prs_frame_detector_0_0, 'event_out'), (self.prs_acquisition_logger_0, 'frame_in'))
        self.msg_connect((self.prs_frame_detector_0_0, 'frame_out'), (self.prs_fft_receiver_0, 'frame_in'))
        self.msg_connect((self.prs_multi_anchor_cycle_0, 'observation_out'), (self.ofdm_prs_ranging_prs_position_solver_0, 'epoch_in'))
        self.msg_connect((self.prs_multi_anchor_cycle_0, 'measurement_out'), (self.prs_csv_logger_0, 'measurement_in'))
        self.msg_connect((self.prs_multi_anchor_cycle_0, 'window_out'), (self.prs_frame_detector_0_0, 'tx_time_in'))
        self.msg_connect((self.prs_multi_anchor_cycle_0, 'solver_measurement_out'), (self.prs_ssrtt_solver_0, 'measurement_in'))
        self.msg_connect((self.prs_multi_anchor_cycle_0, 'solver_tx_out'), (self.prs_ssrtt_solver_0, 'tx_time_in'))
        self.msg_connect((self.prs_phase_slope_estimator_0, 'measurement_out'), (self.prs_multi_anchor_cycle_0, 'measurement_in'))
        self.msg_connect((self.prs_rx_timekeeper_0, 'clock_out'), (self.prs_multi_anchor_cycle_0, 'clock_in'))
        self.msg_connect((self.prs_rx_timekeeper_0, 'timed_trigger_out'), (self.prs_source, 'trigger'))
        self.msg_connect((self.prs_source, 'tx_time_out'), (self.prs_multi_anchor_cycle_0, 'tx_time_in'))
        self.msg_connect((self.prs_ssrtt_solver_0, 'ssrtt_out'), (self.prs_multi_anchor_cycle_0, 'range_in'))
        self.connect((self.prs_source, 0), (self.uhd_usrp_sink_0, 0))
        self.connect((self.uhd_usrp_source_0_0, 0), (self.prs_frame_detector_0_0, 0))
        self.connect((self.uhd_usrp_source_0_0, 0), (self.prs_rx_timekeeper_0, 0))


    def get_anchor_config(self):
        return self.anchor_config

    def set_anchor_config(self, anchor_config):
        self.anchor_config = anchor_config
        self.set_anchor_ids(self.anchor_config[0])

    def get_tx_gain(self):
        return self.tx_gain

    def set_tx_gain(self, tx_gain):
        self.tx_gain = tx_gain
        self.uhd_usrp_sink_0.set_gain(self.tx_gain, 0)

    def get_time_delays(self):
        return self.time_delays

    def set_time_delays(self, time_delays):
        self.time_delays = time_delays

    def get_samp_rate(self):
        return self.samp_rate

    def set_samp_rate(self, samp_rate):
        self.samp_rate = samp_rate
        self.uhd_usrp_sink_0.set_samp_rate(self.samp_rate)
        self.uhd_usrp_sink_0.set_bandwidth(self.samp_rate, 0)
        self.uhd_usrp_source_0_0.set_samp_rate(self.samp_rate)
        self.uhd_usrp_source_0_0.set_bandwidth(self.samp_rate, 0)

    def get_rx_gain(self):
        return self.rx_gain

    def set_rx_gain(self, rx_gain):
        self.rx_gain = rx_gain
        self.uhd_usrp_source_0_0.set_gain(self.rx_gain, 0)

    def get_receive_late_s(self):
        return self.receive_late_s

    def set_receive_late_s(self, receive_late_s):
        self.receive_late_s = receive_late_s

    def get_receive_early_s(self):
        return self.receive_early_s

    def set_receive_early_s(self, receive_early_s):
        self.receive_early_s = receive_early_s

    def get_processing_grace_s(self):
        return self.processing_grace_s

    def set_processing_grace_s(self, processing_grace_s):
        self.processing_grace_s = processing_grace_s

    def get_obs_log(self):
        return self.obs_log

    def set_obs_log(self, obs_log):
        self.obs_log = obs_log

    def get_center_freq(self):
        return self.center_freq

    def set_center_freq(self, center_freq):
        self.center_freq = center_freq
        self.uhd_usrp_sink_0.set_center_freq(self.center_freq, 0)
        self.uhd_usrp_source_0_0.set_center_freq(self.center_freq, 0)

    def get_anchor_ids(self):
        return self.anchor_ids

    def set_anchor_ids(self, anchor_ids):
        self.anchor_ids = anchor_ids




def snipfcn_snippet_uhd_utc_sync(self):
    utc_secs, utc_frac = ofdm_prs_ranging.align_usrp_zero_epoch_utc(
        self.uhd_usrp_source_0_0,
        use_external_pps=self.use_external_pps,
    )
    self.prs_imu_csv_logger_0.set_utc_base(utc_secs, utc_frac)


def snippets_main_after_init(tb):
    snipfcn_snippet_uhd_utc_sync(tb)


def main(top_block_cls=prs_ssrtt_initiator_complete_epoch, options=None):
    tb = top_block_cls()
    snippets_main_after_init(tb)

    def sig_handler(sig=None, frame=None):
        tb.stop()
        tb.wait()

        sys.exit(0)

    signal.signal(signal.SIGINT, sig_handler)
    signal.signal(signal.SIGTERM, sig_handler)

    tb.start()
    tb.flowgraph_started.set()

    try:
        input('Press Enter to quit: ')
    except EOFError:
        pass
    tb.stop()
    tb.wait()


if __name__ == '__main__':
    main()
