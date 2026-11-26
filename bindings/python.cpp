#include <pybind11/pybind11.h>
#include <pybind11/eigen.h>
#include <pybind11/stl.h>
#include <odom_variance_bridge/position_consistency.hpp>

namespace py = pybind11;
using lio_output::PositionConsistency;
PYBIND11_MODULE(odom_consistency, module) {
  using Result = PositionConsistency::Result;
  py::class_<Result>(module, "Result")
      .def("exceeds_residual_limit", &Result::exceeds_residual_limit,
           py::arg("limit_cm") = PositionConsistency::default_residual_limit_cm)
      .def_readonly("residual_cm", &Result::residual_cm)
      .def_readonly("residual_rms_cm", &Result::residual_rms_cm)
      .def_readonly("position_variance_m2", &Result::position_variance_m2);
  py::class_<PositionConsistency>(module, "PositionConsistency")
      .def(py::init<>())
      .def_property_readonly("residual_stamp_ns", &PositionConsistency::residual_stamp_ns)
      .def("update_world", &PositionConsistency::update_world, py::arg("stamp_ns"),
           py::arg("reset_counter"), py::arg("position_m"), py::arg("world_velocity_m_s"))
      .def("update_body", &PositionConsistency::update_body, py::arg("stamp_ns"),
           py::arg("reset_counter"), py::arg("position_m"), py::arg("q_wxyz"),
           py::arg("body_velocity_m_s"));
}
