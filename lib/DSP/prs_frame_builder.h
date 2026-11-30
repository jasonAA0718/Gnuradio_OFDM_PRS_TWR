/* -*- c++ -*- */
/*
 * Copyright 2026 GNU Radio ZC TWR contributors.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef INCLUDED_OFDM_PRS_RANGING_PRS_FRAME_BUILDER_H
#define INCLUDED_OFDM_PRS_RANGING_PRS_FRAME_BUILDER_H

#include "prs_payload_codec.h"
#include "prs_phy_geometry.h"
#include <gnuradio/gr_complex.h>
#include <cstdint>
#include <vector>

namespace gr {
namespace ofdm_prs_ranging {

struct prs_frame_config {
    double samp_rate;
    int fft_len;
    int cp_len;
    int active_bins;
    int prs_symbols;
    int preamble_len;
    int preamble_repeats;
    int coarse_sync_len;
    int payload_len;
    float tx_amp;
    uint32_t seed;
    int coarse_zc_root = phy::poll_zc_root;
    int mc_ds_gold_code_id = phy::mc_ds_gold_code_id;
    bool guard_band = false;
};

struct prs_frame {
    std::vector<gr_complex> samples;
    int prs_start = 0;
    int prs_len = 0;
    int payload_start = 0;
    int payload_len = 0;
};

class prs_frame_builder
{
public:
    static prs_frame build(const prs_frame_config& cfg);
    static prs_frame build(const prs_frame_config& cfg, const prs_payload_info& payload);
    static void normalize_sections(std::vector<gr_complex>& samples,
                                   const prs_frame_config& cfg,
                                   int payload_start,
                                   int payload_len,
                                   int prs_start,
                                   int prs_len);
};

} // namespace ofdm_prs_ranging
} // namespace gr

#endif /* INCLUDED_OFDM_PRS_RANGING_PRS_FRAME_BUILDER_H */
