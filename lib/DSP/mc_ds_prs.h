/* -*- c++ -*- */
/*
 * Copyright 2026 GNU Radio ZC TWR contributors.
 *
 * SPDX-License-Identifier: GPL-3.0-or-later
 */

#ifndef INCLUDED_OFDM_PRS_RANGING_MC_DS_PRS_H
#define INCLUDED_OFDM_PRS_RANGING_MC_DS_PRS_H

#include "gold127_codes.h"
#include "prs_phy_geometry.h"
#include <gnuradio/gr_complex.h>
#include <array>
#include <cstddef>
#include <cstdint>

namespace gr {
namespace ofdm_prs_ranging {

constexpr int mc_ds_fft_len = phy::fft_len;
constexpr int mc_ds_cp_len = phy::cp_len;
constexpr int mc_ds_symbol_count = phy::prs_symbols;
// Each burst uses a prefix of the Gold code. Channel CFO needs adjacent symbols.
static_assert(mc_ds_symbol_count >= 2 && mc_ds_symbol_count <= gold127_code_length);
constexpr int mc_ds_bin_period = 4;
constexpr int mc_ds_data_bin_remainder = 3;
constexpr int mc_ds_data_bin_count = 128;
constexpr int mc_ds_pilot_bin_count = 384;
constexpr int mc_ds_default_gold_code_id = phy::mc_ds_gold_code_id;

constexpr char mc_ds_data_scrambler[] =
    "1101110100111011011101111000111100101011000010000110100011100101"
    "0011001111010100001010011100101010111100010101000110100000111000";
static_assert(sizeof(mc_ds_data_scrambler) - 1 == mc_ds_data_bin_count,
              "MC-DS data scrambler must contain 128 bits");

struct mc_ds_golay_pair {
    std::array<int8_t, mc_ds_fft_len> a{};
    std::array<int8_t, mc_ds_fft_len> b{};
};

constexpr mc_ds_golay_pair make_mc_ds_golay_pair()
{
    mc_ds_golay_pair pair{};
    pair.a[0] = 1;
    pair.b[0] = 1;
    for (int length = 1; length < mc_ds_fft_len; length *= 2) {
        for (int i = 0; i < length; ++i) {
            const int8_t old_a = pair.a[static_cast<size_t>(i)];
            const int8_t old_b = pair.b[static_cast<size_t>(i)];
            pair.a[static_cast<size_t>(length + i)] = old_b;
            pair.b[static_cast<size_t>(i)] = old_a;
            pair.b[static_cast<size_t>(length + i)] = -old_b;
        }
    }
    return pair;
}

constexpr auto mc_ds_golay = make_mc_ds_golay_pair();

inline bool mc_ds_is_data_bin(int native_fft_bin)
{
    return native_fft_bin % mc_ds_bin_period == mc_ds_data_bin_remainder;
}

// Preserve logical q (including its scrambler chip) when moving edge data.
constexpr int mc_ds_data_native(int q, bool guard_band)
{
    constexpr std::array<int, 9> interior_signed = {-159, -119, -79, -39, 21, 61, 101, 141, 181};
    if (guard_band && q >= 59 && q <= 67)
        return (interior_signed[q - 59] + mc_ds_fft_len) % mc_ds_fft_len;
    return q * mc_ds_bin_period + mc_ds_data_bin_remainder;
}

constexpr auto make_guard_bin_map()
{
    std::array<int, mc_ds_fft_len> map{};
    for (int k = 0; k < mc_ds_fft_len; ++k)
        map[k] = k > 238 && k < mc_ds_fft_len - 238 ? -2 : -1;
    for (int q = 0; q < mc_ds_data_bin_count; ++q)
        map[mc_ds_data_native(q, true)] = q;
    return map;
}

constexpr auto guard_bin_map = make_guard_bin_map();
// Nonnegative values index data, -1 denotes a pilot and -2 a null.
inline int mc_ds_slot(int native, bool guard_band)
{
    if (guard_band)
        return guard_bin_map[native];
    return mc_ds_is_data_bin(native) ? native / mc_ds_bin_period : -1;
}

inline bool mc_ds_is_rx_pilot(int native_fft_bin, bool exclude_dc, bool guard_band = false)
{
    return mc_ds_slot(native_fft_bin, guard_band) == -1 && (!exclude_dc || native_fft_bin != 0);
}

inline int mc_ds_data_index(int native_fft_bin)
{
    return native_fft_bin / mc_ds_bin_period;
}

inline int mc_ds_ordered_to_native_bin(int ordered_bin)
{
    return (ordered_bin + mc_ds_fft_len / 2) % mc_ds_fft_len;
}

inline int mc_ds_native_to_ordered_bin(int native_fft_bin)
{
    return (native_fft_bin + mc_ds_fft_len / 2) % mc_ds_fft_len;
}

inline uint8_t mc_ds_scrambler_bit(int data_index)
{
    return static_cast<uint8_t>(mc_ds_data_scrambler[data_index] - '0');
}

inline float mc_ds_gold_chip(int code_id, int symbol_index)
{
    return static_cast<float>(
        gold127_codes[static_cast<size_t>(code_id)][static_cast<size_t>(symbol_index)]);
}

inline gr_complex mc_ds_golay_pilot(int symbol_index, int native_fft_bin)
{
    const auto& sequence = symbol_index % 2 == 0 ? mc_ds_golay.a : mc_ds_golay.b;
    return gr_complex(static_cast<float>(sequence[static_cast<size_t>(native_fft_bin)]),
                      0.0f);
}

inline gr_complex mc_ds_pilot(int symbol_index, int native_fft_bin, int code_id)
{
    return mc_ds_gold_chip(code_id, symbol_index) *
           mc_ds_golay_pilot(symbol_index, native_fft_bin);
}

} // namespace ofdm_prs_ranging
} // namespace gr

#endif /* INCLUDED_OFDM_PRS_RANGING_MC_DS_PRS_H */
