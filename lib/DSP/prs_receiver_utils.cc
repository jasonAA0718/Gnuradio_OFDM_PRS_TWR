/* -*- c++ -*- */
/*
 * Copyright 2026 GNU Radio ZC TWR contributors.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#include "mc_ds_prs.h"
#include "prs_receiver_utils.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gr {
namespace ofdm_prs_ranging {

namespace {
constexpr double pi = 3.141592653589793238462643383279502884;
} // namespace

int prs_start_offset(const prs_rx_config& cfg)
{
    return phy::prs_start_samples(cfg.preamble_len, cfg.preamble_repeats, cfg.coarse_sync_len) + cfg.payload_len;
}

int prs_len(const prs_rx_config& cfg)
{
    return cfg.prs_symbols * (cfg.fft_len + cfg.cp_len);
}

int frame_len(const prs_rx_config& cfg)
{
    return phy::frame_samples(cfg.preamble_len, cfg.preamble_repeats, cfg.coarse_sync_len,
                              cfg.fft_len, cfg.cp_len, cfg.prs_symbols) + cfg.payload_len;
}

std::vector<gr_complex> coarse_sync_sequence(int root)
{
    constexpr int len = phy::zc_chip_count;
    std::vector<gr_complex> seq;
    seq.reserve(phy::coarse_sync_len);
    int effective_root = root % len;
    if (effective_root <= 0) {
        effective_root += len;
    }
    for (int n = 0; n < len; ++n) {
        const double phase =
            -pi * effective_root * n * (n + 1) / static_cast<double>(len);
        const gr_complex chip(static_cast<float>(std::cos(phase)),
                              static_cast<float>(std::sin(phase)));
        seq.insert(seq.end(), phy::zc_samples_per_chip, chip);
    }
    return seq;
}

double coarse_sync_energy(const std::vector<gr_complex>& sequence)
{
    double energy = 0.0;
    for (const auto& sample : sequence) {
        energy += std::norm(sample);
    }
    return energy;
}

std::vector<gr_complex> prs_pilots(const prs_rx_config& cfg)
{
    if (cfg.fft_len != mc_ds_fft_len || cfg.active_bins != mc_ds_fft_len ||
        cfg.prs_symbols != mc_ds_symbol_count) {
        throw std::invalid_argument(
            "MC-DS PRS pilot geometry must match the shared PHY profile");
    }

    std::vector<gr_complex> pilots;
    pilots.reserve(static_cast<size_t>(cfg.prs_symbols * cfg.active_bins));
    for (int sym = 0; sym < cfg.prs_symbols; ++sym) {
        for (int fft_bin = cfg.fft_len / 2; fft_bin < cfg.fft_len; ++fft_bin) {
            pilots.push_back(mc_ds_slot(fft_bin, cfg.guard_band) != -1
                                 ? gr_complex(0.0f, 0.0f)
                                 : mc_ds_pilot(sym, fft_bin, cfg.mc_ds_gold_code_id));
        }
        for (int fft_bin = 0; fft_bin < cfg.fft_len / 2; ++fft_bin) {
            pilots.push_back(mc_ds_slot(fft_bin, cfg.guard_band) != -1
                                 ? gr_complex(0.0f, 0.0f)
                                 : mc_ds_pilot(sym, fft_bin, cfg.mc_ds_gold_code_id));
        }
    }
    return pilots;
}

std::vector<float> mc_ds_pilot_frequencies(const prs_rx_config& cfg, bool exclude_dc)
{
    if (cfg.fft_len != mc_ds_fft_len || cfg.active_bins != mc_ds_fft_len) {
        throw std::invalid_argument("MC-DS pilot frequencies require 512 full-band bins");
    }
    const auto all = active_frequencies(cfg);
    std::vector<float> pilots;
    pilots.reserve(mc_ds_pilot_bin_count);
    for (int ordered_bin = 0; ordered_bin < cfg.active_bins; ++ordered_bin) {
        if (mc_ds_is_rx_pilot(mc_ds_ordered_to_native_bin(ordered_bin), exclude_dc, cfg.guard_band)) {
            pilots.push_back(all[static_cast<size_t>(ordered_bin)]);
        }
    }
    return pilots;
}

std::vector<float> active_frequencies(const prs_rx_config& cfg)
{
    std::vector<float> freq;
    freq.reserve(cfg.active_bins);
    const double spacing = cfg.samp_rate / static_cast<double>(cfg.fft_len);
    if (cfg.active_bins == cfg.fft_len) {
        for (int b = -cfg.fft_len / 2; b < cfg.fft_len / 2; ++b) {
            freq.push_back(static_cast<float>(b * spacing));
        }
        return freq;
    }

    const int half_active = cfg.active_bins / 2;
    for (int b = -half_active; b < 0; ++b) {
        freq.push_back(static_cast<float>(b * spacing));
    }
    for (int b = 1; b <= half_active; ++b) {
        freq.push_back(static_cast<float>(b * spacing));
    }
    return freq;
}

prs_cfo_estimate estimate_prs_cp_cfo(const gr_complex* frame,
                                     size_t frame_size,
                                     const prs_rx_config& cfg,
                                     double unwrap_reference_hz)
{
    prs_cfo_estimate result;
    if (frame == nullptr || cfg.samp_rate <= 0.0 || cfg.fft_len <= 0 || cfg.cp_len <= 0 ||
        cfg.prs_symbols <= 0) {
        return result;
    }

    const int start = prs_start_offset(cfg);
    const size_t needed = static_cast<size_t>(start + prs_len(cfg));
    if (frame_size < needed) {
        return result;
    }

    std::complex<double> corr(0.0, 0.0);
    double cp_power = 0.0;
    double tail_power = 0.0;
    for (int sym = 0; sym < cfg.prs_symbols; ++sym) {
        const size_t symbol_start =
            static_cast<size_t>(start + sym * (cfg.fft_len + cfg.cp_len));
        for (int n = 0; n < cfg.cp_len; ++n) {
            const auto cp = frame[symbol_start + static_cast<size_t>(n)];
            const auto tail = frame[symbol_start + static_cast<size_t>(cfg.fft_len + n)];
            corr += std::conj(std::complex<double>(cp.real(), cp.imag())) *
                    std::complex<double>(tail.real(), tail.imag());
            cp_power += std::norm(cp);
            tail_power += std::norm(tail);
        }
    }

    const double denom = std::sqrt(cp_power * tail_power);
    if (!(denom > 0.0)) {
        return result;
    }

    double phase = std::atan2(corr.imag(), corr.real());
    if (std::isfinite(unwrap_reference_hz)) {
        const double reference_phase =
            2.0 * pi * unwrap_reference_hz * cfg.fft_len / cfg.samp_rate;
        phase += 2.0 * pi * std::round((reference_phase - phase) / (2.0 * pi));
    }
    result.hz = phase * cfg.samp_rate / (2.0 * pi * static_cast<double>(cfg.fft_len));
    result.coherence = std::min(1.0, std::abs(corr) / denom);
    result.valid = std::isfinite(result.hz) && std::isfinite(result.coherence);
    return result;
}

std::vector<float> unwrap_phase(const std::vector<gr_complex>& samples)
{
    return unwrap_phase(samples.data(), samples.size());
}

std::vector<float> unwrap_phase(const gr_complex* samples, size_t size)
{
    std::vector<float> phase;
    phase.reserve(size);
    float offset = 0.0f;
    float prev = 0.0f;
    bool have_prev = false;
    for (size_t i = 0; i < size; ++i) {
        const auto& sample = samples[i];
        float p = std::atan2(sample.imag(), sample.real());
        if (have_prev) {
            const float delta = p + offset - prev;
            if (delta > static_cast<float>(pi)) {
                offset -= static_cast<float>(2.0 * pi);
            } else if (delta < static_cast<float>(-pi)) {
                offset += static_cast<float>(2.0 * pi);
            }
        }
        p += offset;
        phase.push_back(p);
        prev = p;
        have_prev = true;
    }
    return phase;
}

bool pdu_get_c32(const pmt::pmt_t& msg, pmt::pmt_t& meta, std::vector<gr_complex>& data)
{
    if (!pmt::is_pair(msg)) {
        return false;
    }
    meta = pmt::car(msg);
    const auto vec = pmt::cdr(msg);
    if (!pmt::is_c32vector(vec)) {
        return false;
    }
    data = pmt::c32vector_elements(vec);
    return true;
}

bool pdu_get_c32_view(const pmt::pmt_t& msg,
                      pmt::pmt_t& meta,
                      const gr_complex*& data,
                      size_t& size)
{
    if (!pmt::is_pair(msg)) {
        return false;
    }
    meta = pmt::car(msg);
    const auto vec = pmt::cdr(msg);
    if (!pmt::is_c32vector(vec)) {
        return false;
    }
    data = pmt::c32vector_elements(vec, size);
    return true;
}

pmt::pmt_t dict_add_double(pmt::pmt_t dict, const std::string& key, double value)
{
    return pmt::dict_add(dict, pmt::mp(key), pmt::from_double(value));
}

pmt::pmt_t dict_add_int(pmt::pmt_t dict, const std::string& key, int64_t value)
{
    return pmt::dict_add(dict, pmt::mp(key), pmt::from_long(value));
}

double dict_ref_double(const pmt::pmt_t& dict, const std::string& key, double fallback)
{
    const auto value = pmt::dict_ref(dict, pmt::mp(key), pmt::PMT_NIL);
    if (pmt::is_real(value)) {
        return pmt::to_double(value);
    }
    if (pmt::is_integer(value)) {
        return static_cast<double>(pmt::to_long(value));
    }
    if (pmt::is_uint64(value)) {
        return static_cast<double>(pmt::to_uint64(value));
    }
    return fallback;
}

uint64_t
dict_ref_uint64(const pmt::pmt_t& dict, const std::string& key, uint64_t fallback)
{
    const auto value = pmt::dict_ref(dict, pmt::mp(key), pmt::PMT_NIL);
    if (pmt::is_uint64(value)) {
        return pmt::to_uint64(value);
    }
    if (pmt::is_integer(value)) {
        return static_cast<uint64_t>(pmt::to_long(value));
    }
    return fallback;
}

} // namespace ofdm_prs_ranging
} // namespace gr
