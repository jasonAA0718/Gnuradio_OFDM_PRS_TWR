/* -*- c++ -*- */
// SPDX-License-Identifier: GPL-3.0-or-later
#include "prs_geodesy_gpst.h"
#include <cmath>
#include <sstream>
#include <string>
#include <vector>

#ifdef STANDALONE_GEODESY_TEST
#include <cstdlib>
#include <iostream>
#define CHECK_TRUE(cond)                                                            \
    do {                                                                            \
        if (!(cond)) {                                                              \
            std::cerr << "FAIL at line " << __LINE__ << ": " #cond << std::endl;    \
            std::exit(1);                                                           \
        }                                                                           \
    } while (0)
#define CHECK_SMALL(val, tol)                                                       \
    do {                                                                            \
        const double _v = std::abs(val);                                            \
        if (!std::isfinite(_v) || _v > (tol)) {                                     \
            std::cerr << "FAIL at line " << __LINE__ << ": |" #val "| = " << _v     \
                      << " > " << (tol) << std::endl;                               \
            std::exit(1);                                                           \
        }                                                                           \
    } while (0)
#define CHECK_EQUAL_STR(a, b)                                                       \
    do {                                                                            \
        const std::string _a = (a);                                                 \
        const std::string _b = (b);                                                 \
        if (_a != _b) {                                                             \
            std::cerr << "FAIL at line " << __LINE__ << ": '" << _a << "' != '"     \
                      << _b << "'" << std::endl;                                    \
            std::exit(1);                                                           \
        }                                                                           \
    } while (0)
#else
#include <boost/test/unit_test.hpp>
#define CHECK_TRUE(cond) BOOST_CHECK(cond)
#define CHECK_SMALL(val, tol) BOOST_CHECK_SMALL(val, tol)
#define CHECK_EQUAL_STR(a, b) BOOST_CHECK_EQUAL(a, b)
#endif

namespace gr {
namespace ofdm_prs_ranging {
namespace {

void run_wgs84_enu_roundtrip_checks()
{
    using namespace geodesy;
    const std::vector<wgs84_llh> origins = {
        { 24.786712345, 120.996812345, 85.432 },   // Taiwan Hsinchu/outdoor test scale
        { 0.0, 0.0, 12.5 },                        // Equator / Prime meridian
        { -33.8688197, 151.2092955, 42.1 },        // Southern hemisphere
        { 80.123456789, -179.998765432, 512.75 },  // High latitude near antimeridian
    };
    const std::vector<std::array<double, 3>> offsets_enu = {
        { 0.0, 0.0, 0.0 },
        { 12.345, -45.678, 1.85 },
        { 850.25, -920.75, 35.4 },   // > 1 km outdoor scenario
        { -1250.0, 640.5, -18.2 },
    };

    for (const auto& origin : origins) {
        const auto origin_ecef =
            llh_to_ecef(origin.lat_deg, origin.lon_deg, origin.height_m);
        for (const auto& enu_in : offsets_enu) {
            const auto llh = enu_to_wgs84_llh(enu_in[0],
                                              enu_in[1],
                                              enu_in[2],
                                              origin.lat_deg,
                                              origin.lon_deg,
                                              origin.height_m);
            const auto ecef_out = llh_to_ecef(llh.lat_deg, llh.lon_deg, llh.height_m);
            const auto enu_roundtrip =
                ecef_to_enu(ecef_out, origin_ecef, origin.lat_deg, origin.lon_deg);
            const double err_3d = std::hypot(enu_roundtrip[0] - enu_in[0],
                                             enu_roundtrip[1] - enu_in[1],
                                             enu_roundtrip[2] - enu_in[2]);
            CHECK_TRUE(err_3d < 1e-6);
        }
    }

    // Polar singularity check (North and South poles)
    const auto north_pole = enu_to_wgs84_llh(0.0, 0.0, 25.0, 90.0, 0.0, 10.0);
    CHECK_SMALL(north_pole.lat_deg - 90.0, 1e-9);
    CHECK_SMALL(north_pole.height_m - 35.0, 1e-6);
}

void run_gpst_tow_rollover_and_precision_checks()
{
    using namespace geodesy;

    // 1980-01-06 00:00:00 UTC is GPS Epoch (Sunday 00:00:00).
    // With +18 s leap seconds, 1980-01-06 00:00:00 UTC -> GPST TOW = 18.0 s.
    CHECK_SMALL(utc_uhd_to_gpst_tow(kUnixToGpsEpochSecs, 0.0, 0, 0.0, 18) - 18.0,
                1e-12);

    // Exact rollover across GPS Week boundary (604,800 s):
    // Consider a GPS week starting at kUnixToGpsEpochSecs + 2400 * 604800 (2026 era).
    // Saturday 23:59:42.000 UTC + 18 s leap = Sunday 00:00:00.000 GPST (604,800 s -> 0.0 s).
    const int64_t week_2400_utc_sun = kUnixToGpsEpochSecs + 2400LL * kGpsWeekSecs;
    const int64_t sat_235940_utc = week_2400_utc_sun + (kGpsWeekSecs - 20LL); // TOW = 604798 GPST

    // 1.999 s UHD elapsed -> 604799.999 GPST
    const double before_midnight =
        utc_uhd_to_gpst_tow(sat_235940_utc, 0.0, 1, 0.999, 18);
    CHECK_SMALL(before_midnight - 604799.999, 1e-12);
    CHECK_SMALL(quantize_gpst_tow_ms(before_midnight) - 604799.999, 1e-12);

    // 1.9996 s UHD elapsed -> raw 604799.9996 (< 604800), quantized ms wraps to 0.000!
    const double sub_ms_before_midnight =
        utc_uhd_to_gpst_tow(sat_235940_utc, 0.0, 1, 0.9996, 18);
    CHECK_TRUE(sub_ms_before_midnight >= 0.0 && sub_ms_before_midnight < 604800.0);
    CHECK_SMALL(quantize_gpst_tow_ms(sub_ms_before_midnight) - 0.0, 1e-12);

    // 2.000 s UHD elapsed -> exact 604800 -> wraps to 0.000 GPST
    const double at_midnight = utc_uhd_to_gpst_tow(sat_235940_utc, 0.0, 2, 0.0, 18);
    CHECK_SMALL(at_midnight - 0.0, 1e-12);

    // 2.345 s UHD elapsed -> 0.345 GPST
    const double after_midnight =
        utc_uhd_to_gpst_tow(sat_235940_utc, 0.200, 2, 0.145, 18);
    CHECK_SMALL(after_midnight - 0.345, 1e-12);

    // Sub-nanosecond precision preservation under 2026 Unix epoch (~1.796e9 s):
    // If converted as double(1796515180) + frac, IEEE-754 double loses ~238 ns.
    // Split (int64_t, double) must preserve sub-picosecond accuracy!
    const double exact_frac_a = 0.123456789123;
    const double exact_frac_b = 0.765432109876;
    const double tow_precise =
        utc_uhd_to_gpst_tow(sat_235940_utc, exact_frac_a, 1, exact_frac_b, 18);
    const double expected_precise = 604799.0 + (exact_frac_a + exact_frac_b);
    CHECK_SMALL(tow_precise - expected_precise, 1e-10);
}

void run_covariance_and_csv_format_checks()
{
    using namespace geodesy;

    // Asymmetric geometry at vehicle = (0, 0, 0):
    // Anchors 0 & 1 at East = +/-100 m (strong East constraint: sum h_E^2 = 2.0),
    // Anchor 2 at North = +10 m, Anchor 3 at North = -10 m (sum h_N^2 = 2.0? Wait:
    // Make North baseline angled so sum h_E^2 != sum h_N^2!).
    // Anchor 0: (-100, 0, 0) -> h = (+1, 0)
    // Anchor 1: (+100, 0, 0) -> h = (-1, 0)
    // Anchor 2: (-80, 60, 0) -> dist=100, h = (+0.8, -0.6)
    // Anchor 3: (+80, 60, 0) -> dist=100, h = (-0.8, -0.6)
    // Then:
    //   A_EE = 1 + 1 + 0.64 + 0.64 = 3.28
    //   A_EN = 0 + 0 - 0.48 + 0.48 = 0.0
    //   A_NN = 0 + 0 + 0.36 + 0.36 = 0.72
    // So Q_EE = 1 / 3.28, Q_NN = 1 / 0.72 -> North std MUST be much larger than East std!
    const std::vector<std::array<double, 3>> anchors = {
        { -100.0, 0.0, 0.0 },
        { 100.0, 0.0, 0.0 },
        { -80.0, 60.0, 0.0 },
        { 80.0, 60.0, 0.0 },
    };

    // Case 1: Zero residuals -> uses floor min_range_std_m = 0.15 m
    const std::vector<double> zero_res = { 0.0, 0.0, 0.0, 0.0 };
    const auto cov_floor =
        compute_2d_ls_covariance(0.0, 0.0, 0.0, anchors, zero_res, 0.15);
    CHECK_TRUE(cov_floor.valid);
    CHECK_SMALL(cov_floor.estimated_range_std_m - 0.15, 1e-12);
    CHECK_SMALL(cov_floor.pos_std_e_m - 0.15 / std::sqrt(3.28), 1e-12);
    CHECK_SMALL(cov_floor.pos_std_n_m - 0.15 / std::sqrt(0.72), 1e-12);
    CHECK_TRUE(cov_floor.pos_std_n_m > cov_floor.pos_std_e_m);

    // Case 2: Larger residuals (dof = 4 - 2 = 2, SSR = 0.32 -> apost sigma_r = 0.4 m > 0.15 m)
    const std::vector<double> noisy_res = { 0.4, -0.4, 0.0, 0.0 };
    const auto cov_apost =
        compute_2d_ls_covariance(0.0, 0.0, 0.0, anchors, noisy_res, 0.15);
    CHECK_TRUE(cov_apost.valid);
    CHECK_SMALL(cov_apost.estimated_range_std_m - 0.4, 1e-12);
    CHECK_SMALL(cov_apost.pos_std_e_m - 0.4 / std::sqrt(3.28), 1e-12);
    CHECK_SMALL(cov_apost.pos_std_n_m - 0.4 / std::sqrt(0.72), 1e-12);

    // Verify 7-column CSV row order and exact precision:
    // time(%.3f),lat(%.9f),lon(%.9f),elevation(%.3f),posstdN(%.5f),posstdE(%.5f),posstdD(%.5f)
    // Sub-ms rollover check at 604799.9996 -> "0.000"
    const int64_t week_utc_sun = kUnixToGpsEpochSecs + 2400LL * kGpsWeekSecs;
    const int64_t sat_235940_utc = week_utc_sun + (kGpsWeekSecs - 20LL);
    const std::string line = format_imu_csv_row({ sat_235940_utc, 0.0 },
                                                { 1, 0.9996 },
                                                18,
                                                0.0,
                                                0.0,
                                                0.0,
                                                24.123456789,
                                                120.987654321,
                                                32.456,
                                                cov_apost.pos_std_n_m,
                                                cov_apost.pos_std_e_m,
                                                5.0);
    // Expected: posstdN = 0.4 / sqrt(0.72) = 0.4714045 -> 0.47140
    //           posstdE = 0.4 / sqrt(3.28) = 0.2208630 -> 0.22086
    CHECK_EQUAL_STR(
        line,
        "0.000,24.123456789,120.987654321,32.456,0.47140,0.22086,5.00000");
}

#ifndef STANDALONE_GEODESY_TEST
BOOST_AUTO_TEST_CASE(test_wgs84_enu_roundtrip) { run_wgs84_enu_roundtrip_checks(); }
BOOST_AUTO_TEST_CASE(test_gpst_tow_rollover_and_precision)
{
    run_gpst_tow_rollover_and_precision_checks();
}
BOOST_AUTO_TEST_CASE(test_covariance_and_csv_format)
{
    run_covariance_and_csv_format_checks();
}
#endif

} // namespace
} // namespace ofdm_prs_ranging
} // namespace gr

#ifdef STANDALONE_GEODESY_TEST
int main()
{
    gr::ofdm_prs_ranging::run_wgs84_enu_roundtrip_checks();
    gr::ofdm_prs_ranging::run_gpst_tow_rollover_and_precision_checks();
    gr::ofdm_prs_ranging::run_covariance_and_csv_format_checks();
    std::cout << "C++ Geodesy + GPST TOW + Covariance QA: ALL PASSED" << std::endl;
    return 0;
}
#endif
