// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef INCLUDED_OFDM_PRS_RANGING_PRS_IMU_CSV_LOGGER_IMPL_H
#define INCLUDED_OFDM_PRS_RANGING_PRS_IMU_CSV_LOGGER_IMPL_H

#include "prs_geodesy_gpst.h"
#include <gnuradio/ofdm_prs_ranging/prs_imu_csv_logger.h>
#include <fstream>
#include <mutex>

namespace gr {
namespace ofdm_prs_ranging {

class prs_imu_csv_logger_impl : public prs_imu_csv_logger
{
public:
    prs_imu_csv_logger_impl(const std::string& path,
                            double origin_lat_deg,
                            double origin_lon_deg,
                            double origin_height_m,
                            int64_t utc_base_secs,
                            double utc_base_frac,
                            int gps_leap_seconds,
                            double fixed_height_std_m,
                            bool append);

    void set_utc_base(int64_t utc_base_secs, double utc_base_frac) override;

private:
    std::ofstream d_file;
    std::mutex d_mutex;
    double d_origin_lat_deg;
    double d_origin_lon_deg;
    double d_origin_height_m;
    geodesy::split_seconds d_utc_base;
    int d_gps_leap_seconds;
    double d_fixed_height_std_m;

    void handle_position(pmt::pmt_t msg);
};

} // namespace ofdm_prs_ranging
} // namespace gr

#endif /* INCLUDED_OFDM_PRS_RANGING_PRS_IMU_CSV_LOGGER_IMPL_H */
