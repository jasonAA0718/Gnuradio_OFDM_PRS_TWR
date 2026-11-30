/* -*- c++ -*- */
/*
 * Copyright 2026 GNU Radio ZC TWR contributors.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef INCLUDED_OFDM_PRS_RANGING_PRS_CHANNEL_ESTIMATOR_H
#define INCLUDED_OFDM_PRS_RANGING_PRS_CHANNEL_ESTIMATOR_H

#include <gnuradio/block.h>
#include <gnuradio/ofdm_prs_ranging/api.h>

namespace gr {
namespace ofdm_prs_ranging {

class OFDM_PRS_RANGING_API prs_channel_estimator : virtual public gr::block
{
public:
    typedef std::shared_ptr<prs_channel_estimator> sptr;
    static sptr make(double samp_rate = 10e6);
    static sptr make(double samp_rate, bool ordered_interpolation, bool exclude_dc);
    static sptr make(double samp_rate, bool ordered_interpolation, bool exclude_dc, bool guard_band);
};

} // namespace ofdm_prs_ranging
} // namespace gr

#endif /* INCLUDED_OFDM_PRS_RANGING_PRS_CHANNEL_ESTIMATOR_H */
