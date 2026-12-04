#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "CDT.h"
#include "controller.hpp"
#include "path.hpp"
#include "perception.hpp"
#include "sim.hpp"
#include "types.hpp"

namespace py = pybind11;

static CDT::EdgeUSet& get_offline_edges() {
    return offline_inner_edges;
}
static CDT::EdgeUSet& get_boundary_edges() {
    return offline_boundary_edges;
}
static std::vector<Cone>& get_center_points() {
    return center_points;
}
static double get_center_line_length() {
    return center_line_length;
}

PYBIND11_MODULE(Controller, m, py::mod_gil_not_used()) {
    py::class_<ControlOutput>(m, "ControlOutput")
        .def(py::init<double, double, double>())
        .def_readwrite("ax", &ControlOutput::ax)
        .def_readwrite("omega_dot", &ControlOutput::omega_dot)
        .def_readwrite("delta", &ControlOutput::delta);

    py::class_<VehicleState>(m, "VehicleState")
        .def(py::init<>())
        .def(py::init<const VehicleState&>()) // copy, e.g. to snapshot the state for compute() on another thread
        .def_readwrite("x", &VehicleState::x)
        .def_readwrite("y", &VehicleState::y)
        .def_readwrite("psi", &VehicleState::psi)
        .def_readwrite("v_x", &VehicleState::v_x)
        .def_readwrite("v_y", &VehicleState::v_y)
        .def_readwrite("r", &VehicleState::r);

    py::enum_<ConeColor>(m, "ConeColor")
        .value("BLUE", ConeColor::BLUE)
        .value("YELLOW", ConeColor::YELLOW)
        .export_values();

    py::class_<Cone>(m, "Cone")
        .def(py::init<double, double, ConeColor>())
        .def_readwrite("x", &Cone::x)
        .def_readwrite("y", &Cone::y)
        .def_readwrite("c", &Cone::c);

    py::class_<CDT::Edge>(m, "Edge")
        .def("v1", &CDT::Edge::v1)
        .def("v2", &CDT::Edge::v2);

    // export the cones
    m.def("get_cones", []() { return cones; }, py::return_value_policy::reference, R"pbdoc()
        Get the list of cones
    )pbdoc");

    // py::class_<Location>(m, "Location")
    //     .def(py::init<double, double>())
    //     .def_readwrite("x", &Location::x)
    //     .def_readwrite("y", &Location::y);
    
    py::class_<Parameters>(m, "Parameters")
        // Parameters(w_3=5.0, ...) overrides individual defaults. unknown names raise an AttributeError
        .def(py::init([](const py::kwargs& kwargs) {
            Parameters params;
            const py::object self = py::cast(&params, py::return_value_policy::reference);
            for (const auto& [key, value] : kwargs) {
                py::setattr(self, key, value);
            }
            return params;
        }))
        .def_readwrite("deltaT_s", &Parameters::deltaT_s)
        .def_readwrite("w_1", &Parameters::w_1)
        .def_readwrite("w_2", &Parameters::w_2)
        .def_readwrite("w_3", &Parameters::w_3)
        .def_readwrite("w_a_x", &Parameters::w_a_x)
        .def_readwrite("w_r_dot", &Parameters::w_r_dot)
        .def_readwrite("w_delta", &Parameters::w_delta)
        .def_readwrite("w_v_theta", &Parameters::w_v_theta)
        .def_readwrite("w_prox", &Parameters::w_prox)
        .def_readwrite("w_delta_rate", &Parameters::w_delta_rate)
        .def_readwrite("A_X_MIN", &Parameters::A_X_MIN)
        .def_readwrite("A_X_MAX", &Parameters::A_X_MAX)
        .def_readwrite("R_DOT_MIN", &Parameters::R_DOT_MIN)
        .def_readwrite("R_DOT_MAX", &Parameters::R_DOT_MAX)
        .def_readwrite("DELTA_MIN", &Parameters::DELTA_MIN)
        .def_readwrite("DELTA_MAX", &Parameters::DELTA_MAX)
        .def_readwrite("V_THETA_MIN", &Parameters::V_THETA_MIN)
        .def_readwrite("V_THETA_MAX", &Parameters::V_THETA_MAX);

    m.def("init", &init, py::arg("params") = py::none(), R"pbdoc(
        Initialize the controller with optional parameters
    )pbdoc");
    // releases the GIL while solving, so other python threads (e.g. drawing) keep running. compute() keeps its own state
    // between calls, so only call it from one thread at a time, and don't modify the vehicle state while it runs
    m.def("compute", &compute, py::call_guard<py::gil_scoped_release>(), R"pbdoc(
        Compute the optimal trajectory, given the vehicle state and the seconds elapsed since the previous call
    )pbdoc");
    m.def("get_control", &get_control, R"pbdoc(
        Extract the next control output from the trajectory returned by compute()
    )pbdoc");
    m.def("get_trajectory", &get_trajectory, R"pbdoc(
        Extract the predicted future vehicle states from the trajectory returned by compute()
    )pbdoc");

    m.def("compute_path", &compute_path_from_percepted_cones, R"pbdoc()
        Compute the triangulation from a list of cones
    )pbdoc");

    // debugging visualization purposes
    m.def("get_offline_edges", &get_offline_edges, py::return_value_policy::reference, R"pbdoc()
        Get the offline edges calculated from compute_path()
    )pbdoc");
    m.def("get_boundary_edges", &get_boundary_edges, py::return_value_policy::reference, R"pbdoc(
        Get the boundary edges calculated from compute_path()
    )pbdoc");
    m.def("get_center_points", &get_center_points, py::return_value_policy::reference, R"pbdoc(
        Get the center points calculated from compute_path()
    )pbdoc");
    m.def("get_center_line_length", &get_center_line_length, R"pbdoc(
        Get the length of the center line calculated from compute_path()
    )pbdoc");

    m.def("sim_step", &sim_step, R"pbdoc(
        Simulate one step of the vehicle dynamics
    )pbdoc");

    m.def("project", [](const double a, const double b) { return project(a, b); }, R"pbdoc(
        Project a point onto a line defined by two points
    )pbdoc");
    m.def("project_seeded", [](const double a, const double b, const double c) { return project(a, b, c); }, R"pbdoc()
        Project a point onto a line defined by two points, with a seed for the optimization algorithm
    )pbdoc");
    m.def("spline_t", [](const double t) -> Eigen::Vector2d { return spline_t(autodiff::dual2nd(t)).cast<double>(); }, R"pbdoc()
        Get the point on the center line corresponding to a given t
    )pbdoc");

    m.def("mock_perception", &mock_perception, R"pbdoc(
        Mock the perception module by directly setting the list of cones
    )pbdoc");

    static py::exception<alglib::ap_error> ex(m, "Alglib::ApError");
    py::register_exception_translator([](std::exception_ptr p) {
        try {
            if (p)
                std::rethrow_exception(p);
        } catch (const alglib::ap_error& e) {
            // Set the Python error using a custom field instead of .what()
            ex(e.msg.c_str());
        }
    });

    m.def("write_matrices_to_file", &write_matrices_to_file);
}