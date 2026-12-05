// SPDX-License-Identifier: GPL-3.0-or-later
#include "prs_imu_csv_logger_impl.h"
#include <gnuradio/io_signature.h>
#include <cmath>
#include <locale>
#include <stdexcept>

namespace gr {
namespace ofdm_prs_ranging {
namespace {

bool extract_uhd_split_time(const pmt::pmt_t& meta, geodesy::split_seconds& out)
{
    const auto try_tuple = [&](const char* key) {
        const auto value = pmt::dict_ref(meta, pmt::mp(key), pmt::PMT_NIL);
        if (!pmt::is_tuple(value) || pmt::length(value) < 2) {
            return false;
        }
        const auto secs = pmt::tuple_ref(value, 0);
        const auto frac = pmt::tuple_ref(value, 1);
        if (!pmt::is_real(frac) || !std::isfinite(pmt::to_double(frac))) {
            return false;
        }
        int64_t full_secs = 0;
        if (pmt::is_uint64(secs)) {
            full_secs = static_cast<int64_t>(pmt::to_uint64(secs));
        } else if (pmt::is_integer(secs)) {
            full_secs = static_cast<int64_t>(pmt::to_long(secs));
        } else {
            return false;
        }
        out = geodesy::normalize_split_seconds(full_secs, pmt::to_double(frac));
        return true;
    };

    if (try_tuple("epoch_uhd_time") || try_tuple("reference_timestamp")) {
        return true;
    }

    for (const char* key : { "t4_mean_timestamp", "reference_timestamp" }) {
        const auto value = pmt::dict_ref(meta, pmt::mp(key), pmt::PMT_NIL);
        if (pmt::is_real(value) && std::isfinite(pmt::to_double(value))) {
            out = geodesy::split_from_double(pmt::to_double(value));
            return true;
        }
    }
    return false;
}

bool extract_std_field(const pmt::pmt_t& meta,
                       const char* std_key,
                       const char* cov_key,
                       double& out_std)
{
    const auto std_val = pmt::dict_ref(meta, pmt::mp(std_key), pmt::PMT_NIL);
    if (pmt::is_real(std_val)) {
        const double val = pmt::to_double(std_val);
        if (std::isfinite(val) && val >= 0.0) {
            out_std = val;
            return true;
        }
    }
    const auto cov_val = pmt::dict_ref(meta, pmt::mp(cov_key), pmt::PMT_NIL);
    if (pmt::is_real(cov_val)) {
        const double cov = pmt::to_double(cov_val);
        if (std::isfinite(cov) && cov >= 0.0) {
            out_std = std::sqrt(cov);
            return true;
        }
    }
    return false;
}

} // namespace

prs_imu_csv_logger::sptr prs_imu_csv_logger::make(const std::string& path,
                                                  double origin_lat_deg,
                                                  double origin_lon_deg,
                                                  double origin_height_m,
                                                  int64_t utc_base_secs,
                                                  double utc_base_frac,
                                                  int gps_leap_seconds,
                                                  double fixed_height_std_m,
                                                  bool append)
{
    return gnuradio::make_block_sptr<prs_imu_csv_logger_impl>(path,
                                                              origin_lat_deg,
                                                              origin_lon_deg,
                                                              origin_height_m,
                                                              utc_base_secs,
                                                              utc_base_frac,
                                                              gps_leap_seconds,
                                                              fixed_height_std_m,
                                                              append);
}

prs_imu_csv_logger_impl::prs_imu_csv_logger_impl(const std::string& path,
                                                 double origin_lat_deg,
                                                 double origin_lon_deg,
                                                 double origin_height_m,
                                                 int64_t utc_base_secs,
                                                 double utc_base_frac,
                                                 int gps_leap_seconds,
                                                 double fixed_height_std_m,
                                                 bool append)
    : gr::block("prs_imu_csv_logger",
                gr::io_signature::make(0, 0, 0),
                gr::io_signature::make(0, 0, 0)),
      d_origin_lat_deg(origin_lat_deg),
      d_origin_lon_deg(origin_lon_deg),
      d_origin_height_m(origin_height_m),
      d_utc_base{ 0, 0.0 },
      d_gps_leap_seconds(gps_leap_seconds),
      d_fixed_height_std_m(fixed_height_std_m)
{
    if (!std::isfinite(origin_lat_deg) || origin_lat_deg < -90.0 ||
        origin_lat_deg > 90.0 || !std::isfinite(origin_lon_deg) ||
        origin_lon_deg < -180.0 || origin_lon_deg > 180.0 ||
        !std::isfinite(origin_height_m)) {
        throw std::invalid_argument("Invalid WGS84 ENU origin coordinates");
    }
    if (!std::isfinite(fixed_height_std_m) || fixed_height_std_m <= 0.0) {
        throw std::invalid_argument("fixed_height_std_m must be finite and positive");
    }
    d_utc_base = geodesy::normalize_split_seconds(utc_base_secs, utc_base_frac);

    bool needs_header = true;
    if (append) {
        std::ifstream existing(path);
        if (existing && existing.peek() != std::ifstream::traits_type::eof()) {
            std::string header;
            std::getline(existing, header);
            if (!header.empty() && header.back() == '\r') {
                header.pop_back();
            }
            if (header != geodesy::kImuCsvHeader) {
                throw std::invalid_argument("IMU CSV header mismatch: " + path);
            }
            needs_header = false;
        }
    }

    d_file.open(path, append ? std::ios::app : std::ios::trunc);
    if (!d_file.is_open()) {
        throw std::runtime_error("Cannot open IMU CSV: " + path);
    }
    d_file.imbue(std::locale::classic());
    if (needs_header) {
        d_file << geodesy::kImuCsvHeader << '\n';
        d_file.flush();
    }

    message_port_register_in(pmt::mp("position_in"));
    set_msg_handler(pmt::mp("position_in"),
                    [this](pmt::pmt_t msg) { handle_position(msg); });
}

void prs_imu_csv_logger_impl::set_utc_base(int64_t utc_base_secs, double utc_base_frac)
{
    const auto normalized =
        geodesy::normalize_split_seconds(utc_base_secs, utc_base_frac);
    std::lock_guard<std::mutex> lock(d_mutex);
    d_utc_base = normalized;
}

void prs_imu_csv_logger_impl::handle_position(pmt::pmt_t msg)
{
    if (!pmt::is_pair(msg) || !pmt::is_dict(pmt::car(msg))) {
        return;
    }
    const auto meta = pmt::car(msg);
    const auto success_pmt = pmt::dict_ref(meta, pmt::mp("success"), pmt::PMT_T);
    if (pmt::eq(success_pmt, pmt::PMT_F)) {
        return;
    }

    const auto position = pmt::dict_ref(meta, pmt::mp("position_m"), pmt::PMT_NIL);
    if (!pmt::is_f64vector(position) || pmt::length(position) != 3) {
        return;
    }
    const double east_m = pmt::f64vector_ref(position, 0);
    const double north_m = pmt::f64vector_ref(position, 1);
    const double up_m = pmt::f64vector_ref(position, 2);
    if (!std::isfinite(east_m) || !std::isfinite(north_m) || !std::isfinite(up_m)) {
        return;
    }

    double pos_std_n_m = NAN;
    double pos_std_e_m = NAN;
    if (!extract_std_field(meta, "pos_std_n_m", "cov_nn_m2", pos_std_n_m) ||
        !extract_std_field(meta, "pos_std_e_m", "cov_ee_m2", pos_std_e_m)) {
        return;
    }

    geodesy::split_seconds uhd_time{};
    if (!extract_uhd_split_time(meta, uhd_time)) {
        return;
    }

    std::lock_guard<std::mutex> lock(d_mutex);
    const std::string line = geodesy::format_imu_csv_row(d_utc_base,
                                                         uhd_time,
                                                         d_gps_leap_seconds,
                                                         east_m,
                                                         north_m,
                                                         up_m,
                                                         d_origin_lat_deg,
                                                         d_origin_lon_deg,
                                                         d_origin_height_m,
                                                         pos_std_n_m,
                                                         pos_std_e_m,
                                                         d_fixed_height_std_m);
    d_file << line << '\n';
    d_file.flush();
    if (!d_file) {
        GR_LOG_ERROR(d_logger, "Failed to write IMU CSV");
    }
}

} // namespace ofdm_prs_ranging
} // namespace gr
