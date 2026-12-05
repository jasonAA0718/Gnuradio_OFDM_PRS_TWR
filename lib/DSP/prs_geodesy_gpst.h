// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef INCLUDED_OFDM_PRS_RANGING_PRS_GEODESY_GPST_H
#define INCLUDED_OFDM_PRS_RANGING_PRS_GEODESY_GPST_H

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace gr {
namespace ofdm_prs_ranging {
namespace geodesy {

constexpr double kWgs84A = 6378137.0;
constexpr double kWgs84F = 1.0 / 298.257223563;
constexpr double kWgs84E2 = kWgs84F * (2.0 - kWgs84F);
constexpr double kWgs84B = kWgs84A * (1.0 - kWgs84F);
constexpr double kWgs84Ep2 = kWgs84E2 / (1.0 - kWgs84E2);
constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

// 1980-01-06 00:00:00 UTC minus 1970-01-01 00:00:00 UTC = 3657 days * 86400 s
constexpr int64_t kUnixToGpsEpochSecs = 315964800LL;
constexpr int64_t kGpsWeekSecs = 604800LL;
constexpr int64_t kGpsWeekMillis = 604800000LL;

struct wgs84_llh {
    double lat_deg;
    double lon_deg;
    double height_m;
};

struct split_seconds {
    int64_t full_secs;
    double frac_secs;
};

struct horizontal_covariance_2d {
    bool valid;
    double cov_ee_m2;
    double cov_en_m2;
    double cov_nn_m2;
    double pos_std_e_m;
    double pos_std_n_m;
    double estimated_range_std_m;
    double hdop;
};

inline std::array<double, 3>
llh_to_ecef(double lat_deg, double lon_deg, double height_m)
{
    const double lat = lat_deg * kDegToRad;
    const double lon = lon_deg * kDegToRad;
    const double slat = std::sin(lat);
    const double clat = std::cos(lat);
    const double slon = std::sin(lon);
    const double clon = std::cos(lon);
    const double prime_vertical = kWgs84A / std::sqrt(1.0 - kWgs84E2 * slat * slat);
    return { (prime_vertical + height_m) * clat * clon,
             (prime_vertical + height_m) * clat * slon,
             (prime_vertical * (1.0 - kWgs84E2) + height_m) * slat };
}

inline std::array<double, 3> ecef_to_enu(const std::array<double, 3>& xyz,
                                         const std::array<double, 3>& origin_xyz,
                                         double origin_lat_deg,
                                         double origin_lon_deg)
{
    const double dx = xyz[0] - origin_xyz[0];
    const double dy = xyz[1] - origin_xyz[1];
    const double dz = xyz[2] - origin_xyz[2];
    const double lat = origin_lat_deg * kDegToRad;
    const double lon = origin_lon_deg * kDegToRad;
    const double slat = std::sin(lat);
    const double clat = std::cos(lat);
    const double slon = std::sin(lon);
    const double clon = std::cos(lon);
    return { -slon * dx + clon * dy,
             -slat * clon * dx - slat * slon * dy + clat * dz,
             clat * clon * dx + clat * slon * dy + slat * dz };
}

inline wgs84_llh enu_to_wgs84_llh(double east_m,
                                  double north_m,
                                  double up_m,
                                  double origin_lat_deg,
                                  double origin_lon_deg,
                                  double origin_height_m)
{
    if (!std::isfinite(east_m) || !std::isfinite(north_m) || !std::isfinite(up_m) ||
        !std::isfinite(origin_lat_deg) || !std::isfinite(origin_lon_deg) ||
        !std::isfinite(origin_height_m)) {
        throw std::invalid_argument("ENU coordinates and WGS84 origin must be finite");
    }
    if (origin_lat_deg < -90.0 || origin_lat_deg > 90.0 || origin_lon_deg < -180.0 ||
        origin_lon_deg > 180.0) {
        throw std::invalid_argument("WGS84 origin latitude/longitude out of range");
    }

    const double lat0 = origin_lat_deg * kDegToRad;
    const double lon0 = origin_lon_deg * kDegToRad;
    const double slat0 = std::sin(lat0);
    const double clat0 = std::cos(lat0);
    const double slon0 = std::sin(lon0);
    const double clon0 = std::cos(lon0);

    const auto origin_ecef = llh_to_ecef(origin_lat_deg, origin_lon_deg, origin_height_m);
    const double x = origin_ecef[0] - slon0 * east_m - slat0 * clon0 * north_m +
                     clat0 * clon0 * up_m;
    const double y = origin_ecef[1] + clon0 * east_m - slat0 * slon0 * north_m +
                     clat0 * slon0 * up_m;
    const double z = origin_ecef[2] + clat0 * north_m + slat0 * up_m;

    const double p = std::hypot(x, y);
    if (p < 1e-12) {
        const double lat_rad = std::copysign(kPi * 0.5, z);
        return { lat_rad * kRadToDeg, 0.0, std::abs(z) - kWgs84B };
    }

    const double lon_deg = std::atan2(y, x) * kRadToDeg;
    double beta = std::atan2(z * kWgs84A, p * kWgs84B);
    double lat_rad = beta;
    for (int iter = 0; iter < 5; ++iter) {
        const double sbeta = std::sin(beta);
        const double cbeta = std::cos(beta);
        lat_rad = std::atan2(z + kWgs84Ep2 * kWgs84B * sbeta * sbeta * sbeta,
                             p - kWgs84E2 * kWgs84A * cbeta * cbeta * cbeta);
        beta = std::atan2((1.0 - kWgs84F) * std::sin(lat_rad), std::cos(lat_rad));
    }

    const double slat = std::sin(lat_rad);
    const double clat = std::cos(lat_rad);
    const double prime_vertical = kWgs84A / std::sqrt(1.0 - kWgs84E2 * slat * slat);
    const double height_m =
        p * clat + (z + kWgs84E2 * prime_vertical * slat) * slat - prime_vertical;
    return { lat_rad * kRadToDeg, lon_deg, height_m };
}

inline split_seconds normalize_split_seconds(int64_t full_secs, double frac_secs)
{
    if (!std::isfinite(frac_secs)) {
        throw std::invalid_argument("Fractional seconds must be finite");
    }
    const double floored = std::floor(frac_secs);
    int64_t carry = static_cast<int64_t>(floored);
    double rem = frac_secs - floored;
    if (rem >= 1.0) {
        rem -= 1.0;
        ++carry;
    } else if (rem < 0.0) {
        rem += 1.0;
        --carry;
    }
    return { full_secs + carry, rem };
}

inline split_seconds split_from_double(double seconds)
{
    if (!std::isfinite(seconds)) {
        throw std::invalid_argument("Seconds value must be finite");
    }
    const double floored = std::floor(seconds);
    return normalize_split_seconds(static_cast<int64_t>(floored), seconds - floored);
}

inline split_seconds mean_split_seconds(const std::vector<split_seconds>& samples)
{
    if (samples.empty()) {
        throw std::invalid_argument("Cannot average empty split_seconds list");
    }
    const int64_t base_secs = samples.front().full_secs;
    double accum = 0.0;
    for (const auto& sample : samples) {
        accum += static_cast<double>(sample.full_secs - base_secs) + sample.frac_secs;
    }
    return normalize_split_seconds(base_secs,
                                   accum / static_cast<double>(samples.size()));
}

inline double utc_uhd_to_gpst_tow(int64_t utc_base_secs,
                                  double utc_base_frac,
                                  int64_t uhd_full_secs,
                                  double uhd_frac_secs,
                                  int gps_leap_seconds = 18)
{
    const auto frac_norm = normalize_split_seconds(0, utc_base_frac + uhd_frac_secs);
    const int64_t gpst_secs = (utc_base_secs - kUnixToGpsEpochSecs) + uhd_full_secs +
                              static_cast<int64_t>(gps_leap_seconds) +
                              frac_norm.full_secs;
    int64_t tow_secs = gpst_secs % kGpsWeekSecs;
    if (tow_secs < 0) {
        tow_secs += kGpsWeekSecs;
    }
    double tow = static_cast<double>(tow_secs) + frac_norm.frac_secs;
    if (tow >= static_cast<double>(kGpsWeekSecs) || tow < 0.0) {
        tow = std::fmod(tow, static_cast<double>(kGpsWeekSecs));
        if (tow < 0.0) {
            tow += static_cast<double>(kGpsWeekSecs);
        }
    }
    return tow;
}

// Quantize GPST TOW to 1 ms resolution while preserving [0, 604800) rollover
// so "%.3f" never formats 604799.9996 as "604800.000".
inline double quantize_gpst_tow_ms(double tow_s)
{
    const int64_t rounded_ms = static_cast<int64_t>(std::llround(tow_s * 1000.0));
    int64_t wrapped_ms = rounded_ms % kGpsWeekMillis;
    if (wrapped_ms < 0) {
        wrapped_ms += kGpsWeekMillis;
    }
    return static_cast<double>(wrapped_ms) / 1000.0;
}

inline horizontal_covariance_2d
compute_2d_ls_covariance(double east_m,
                         double north_m,
                         double vehicle_height_m,
                         const std::vector<std::array<double, 3>>& anchor_positions_m,
                         const std::vector<double>& residuals_m,
                         double min_range_std_m)
{
    horizontal_covariance_2d out{ false, NAN, NAN, NAN, NAN, NAN, NAN, NAN };
    const size_t n = anchor_positions_m.size();
    if (n < 3 || residuals_m.size() != n || !std::isfinite(east_m) ||
        !std::isfinite(north_m) || !std::isfinite(vehicle_height_m) ||
        !std::isfinite(min_range_std_m) || min_range_std_m <= 0.0) {
        return out;
    }

    double a_ee = 0.0;
    double a_en = 0.0;
    double a_nn = 0.0;
    double ssr = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const double de = east_m - anchor_positions_m[i][0];
        const double dn = north_m - anchor_positions_m[i][1];
        const double du = vehicle_height_m - anchor_positions_m[i][2];
        const double dist = std::hypot(de, dn, du);
        const double res = residuals_m[i];
        if (!std::isfinite(dist) || dist <= 1e-12 || !std::isfinite(res)) {
            return out;
        }
        const double he = de / dist;
        const double hn = dn / dist;
        a_ee += he * he;
        a_en += he * hn;
        a_nn += hn * hn;
        ssr += res * res;
    }

    const double det = a_ee * a_nn - a_en * a_en;
    if (!std::isfinite(det) || det <= 1e-12) {
        return out;
    }

    // Inverse of [a_ee, a_en; a_en, a_nn]:
    // Q_EE = a_nn / det, Q_EN = -a_en / det, Q_NN = a_ee / det
    const double q_ee = a_nn / det;
    const double q_en = -a_en / det;
    const double q_nn = a_ee / det;
    if (q_ee < 0.0 || q_nn < 0.0 || !std::isfinite(q_ee) || !std::isfinite(q_nn)) {
        return out;
    }

    const double dof = static_cast<double>(n - 2);
    const double min_var = min_range_std_m * min_range_std_m;
    const double apost_var = ssr / dof;
    const double sigma_r_sq = std::max(min_var, apost_var);

    out.cov_ee_m2 = sigma_r_sq * q_ee;
    out.cov_en_m2 = sigma_r_sq * q_en;
    out.cov_nn_m2 = sigma_r_sq * q_nn;
    out.pos_std_e_m = std::sqrt(out.cov_ee_m2);
    out.pos_std_n_m = std::sqrt(out.cov_nn_m2);
    out.estimated_range_std_m = std::sqrt(sigma_r_sq);
    out.hdop = std::sqrt(q_ee + q_nn);
    out.valid = std::isfinite(out.pos_std_e_m) && std::isfinite(out.pos_std_n_m) &&
                std::isfinite(out.hdop);
    return out;
}

constexpr const char* kImuCsvHeader =
    "time,lat,lon,elevation,posstdN,posstdE,posstdD";

inline std::string format_imu_csv_row(const split_seconds& utc_base,
                                      const split_seconds& uhd_time,
                                      int gps_leap_seconds,
                                      double east_m,
                                      double north_m,
                                      double up_m,
                                      double origin_lat_deg,
                                      double origin_lon_deg,
                                      double origin_height_m,
                                      double pos_std_n_m,
                                      double pos_std_e_m,
                                      double pos_std_d_m)
{
    if (!std::isfinite(pos_std_n_m) || pos_std_n_m < 0.0 ||
        !std::isfinite(pos_std_e_m) || pos_std_e_m < 0.0 ||
        !std::isfinite(pos_std_d_m) || pos_std_d_m <= 0.0) {
        throw std::invalid_argument("Position standard deviations must be valid");
    }
    const auto llh = enu_to_wgs84_llh(
        east_m, north_m, up_m, origin_lat_deg, origin_lon_deg, origin_height_m);
    const double raw_tow = utc_uhd_to_gpst_tow(utc_base.full_secs,
                                               utc_base.frac_secs,
                                               uhd_time.full_secs,
                                               uhd_time.frac_secs,
                                               gps_leap_seconds);
    const double tow_ms = quantize_gpst_tow_ms(raw_tow);

    std::ostringstream row;
    row.imbue(std::locale::classic());
    row << std::fixed
        << std::setprecision(3) << tow_ms << ','
        << std::setprecision(9) << llh.lat_deg << ','
        << std::setprecision(9) << llh.lon_deg << ','
        << std::setprecision(3) << llh.height_m << ','
        << std::setprecision(5) << pos_std_n_m << ','
        << std::setprecision(5) << pos_std_e_m << ','
        << std::setprecision(5) << pos_std_d_m;
    return row.str();
}

} // namespace geodesy
} // namespace ofdm_prs_ranging
} // namespace gr

#endif /* INCLUDED_OFDM_PRS_RANGING_PRS_GEODESY_GPST_H */
