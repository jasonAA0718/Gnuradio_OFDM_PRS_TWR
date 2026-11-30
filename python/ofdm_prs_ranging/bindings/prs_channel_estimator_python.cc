#include <pybind11/pybind11.h>
namespace py = pybind11;
#include <gnuradio/ofdm_prs_ranging/prs_channel_estimator.h>

void bind_prs_channel_estimator(py::module& m)
{
    using block = gr::ofdm_prs_ranging::prs_channel_estimator;
    py::class_<block, gr::block, gr::basic_block, std::shared_ptr<block>>(
        m, "prs_channel_estimator")
        .def(py::init(py::overload_cast<double, bool, bool, bool>(&block::make)),
             py::arg("samp_rate") = 10e6,
             py::arg("ordered_interpolation") = false,
             py::arg("exclude_dc") = false,
             py::arg("guard_band") = false);
}
