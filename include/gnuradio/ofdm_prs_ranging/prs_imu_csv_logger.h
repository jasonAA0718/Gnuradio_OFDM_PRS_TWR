// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef INCLUDED_OFDM_PRS_RANGING_PRS_IMU_CSV_LOGGER_H
#define INCLUDED_OFDM_PRS_RANGING_PRS_IMU_CSV_LOGGER_H

#include <gnuradio/block.h>
#include <gnuradio/ofdm_prs_ranging/api.h>
#include <cstdint>
#include <string>

namespace gr {
namespace ofdm_prs_ranging {

/*!
 * \brief Standardized 7-column loosely-coupled IMU fusion CSV logger.
 *
 * Emits one CSV row per valid position_out PDU from prs_position_solver:
 *   time,lat,lon,elevation,posstdN,posstdE,posstdD
 */
class OFDM_PRS_RANGING_API prs_imu_csv_logger : virtual public gr::block
{
public:
    using sptr = std::shared_ptr<prs_imu_csv_logger>;
    static sptr make(const std::string& path = "prs_imu_positions.csv",
                     double origin_lat_deg = 0.0,
                     double origin_lon_deg = 0.0,
                     double origin_height_m = 0.0,
                     int64_t utc_base_secs = 0,
                     double utc_base_frac = 0.0,
                     int gps_leap_seconds = 18,
                     double fixed_height_std_m = 5.0,
                     bool append = true);

    virtual void set_utc_base(int64_t utc_base_secs, double utc_base_frac) = 0;
};

} // namespace ofdm_prs_ranging
} // namespace gr
#endif /* INCLUDED_OFDM_PRS_RANGING_PRS_IMU_CSV_LOGGER_H */
