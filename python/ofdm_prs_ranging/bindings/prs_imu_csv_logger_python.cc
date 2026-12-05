// SPDX-License-Identifier: GPL-3.0-or-later
#include <gnuradio/ofdm_prs_ranging/prs_imu_csv_logger.h>
#include <pybind11/pybind11.h>

namespace py = pybind11;

void bind_prs_imu_csv_logger(py::module& m)
{
    using block = gr::ofdm_prs_ranging::prs_imu_csv_logger;
    py::class_<block, gr::block, gr::basic_block, std::shared_ptr<block>>(
        m, "prs_imu_csv_logger")
        .def(py::init(&block::make),
             py::arg("path") = "prs_imu_positions.csv",
             py::arg("origin_lat_deg") = 0.0,
             py::arg("origin_lon_deg") = 0.0,
             py::arg("origin_height_m") = 0.0,
             py::arg("utc_base_secs") = 0,
             py::arg("utc_base_frac") = 0.0,
             py::arg("gps_leap_seconds") = 18,
             py::arg("fixed_height_std_m") = 5.0,
             py::arg("append") = true)
        .def("set_utc_base",
             &block::set_utc_base,
             py::arg("utc_base_secs"),
             py::arg("utc_base_frac") = 0.0);
}
