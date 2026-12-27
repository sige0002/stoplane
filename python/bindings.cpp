// SPDX-License-Identifier: Apache-2.0
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <stoplane/guard.hpp>

namespace py = pybind11;
using namespace stoplane;
using Vector = std::vector<double>;

namespace {
Vec3 vec(py::handle h) {
    const auto x = h.cast<std::array<double, 3>>();
    return {x[0], x[1], x[2]};
}
auto point(Vec3 p) {
    return py::make_tuple(p.x, p.y, p.z);
}
Model make_model(const py::dict &spec) {
    std::vector<Joint> joints;
    std::vector<Capsule> caps;
    std::vector<Plane> planes;
    for (auto o : spec["joints"]) {
        const auto j = o.cast<py::dict>();
        joints.push_back({j["name"].cast<std::string>(), j["parent"].cast<int>(), vec(j["xyz"]),
                          vec(j["rpy"]), vec(j["axis"]), j["lower"].cast<double>(),
                          j["upper"].cast<double>(), j["speed"].cast<double>(),
                          j["acceleration"].cast<double>(), j["prismatic"].cast<bool>(),
                          j["error"].cast<double>()});
    }
    for (auto o : spec["capsules"]) {
        const auto c = o.cast<py::dict>();
        caps.push_back({c["name"].cast<std::string>(), c["joint"].cast<int>(), vec(c["a"]),
                        vec(c["b"]), c["radius"].cast<double>()});
    }
    for (auto o : spec["planes"]) {
        const auto p = o.cast<py::dict>();
        planes.push_back(
            {p["name"].cast<std::string>(), vec(p["normal"]), p["offset"].cast<double>()});
    }
    return Model(std::move(joints), std::move(caps), std::move(planes),
                 spec["ignore"].cast<Model::Exclusions>());
}
State state(const Vector &src, int n) {
    State result{};
    if (src.size() != static_cast<std::size_t>(n)) {
        result.fill(std::numeric_limits<double>::quiet_NaN());
    } else {
        std::copy_n(src.begin(), n, result.begin());
    }
    return result;
}
py::tuple array(const State &s, int n) {
    py::tuple result(n);
    for (int j = 0; j < n; j++)
        result[j] = s[j];
    return result;
}
py::tuple check(const Model &m, const Check &c) {
    py::tuple names;
    if (c.first >= 0) {
        if (c.second >= 0)
            names = py::make_tuple(m.shape_name(c.first), m.shape_name(c.second));
        else
            names = py::make_tuple(m.joint(c.first).name);
    }
    return py::make_tuple(label(c.issue), std::isfinite(c.gap) ? py::cast(c.gap) : py::none(),
                          names, c.u, c.evaluations);
}

struct BoundGuard {
    const Model &m;
    Guard guard;
    BoundGuard(const Model &model, double dt, double margin, double coast, double gain,
               double action_timeout, double state_timeout, double tracking_limit, int budget,
               double omega, double activation, int iterations)
        : m(model), guard(model, {dt, margin, coast, gain, action_timeout, state_timeout,
                                  tracking_limit, budget, omega, activation, iterations}) {}
    py::tuple step(const Vector &q, const Vector &v, const Vector &target, double now,
                   double state_time, double action_time, const std::string &request) {
        const auto n = m.dof();
        Issue why = Issue::invalid_target;
        if (request.empty())
            why = Issue::ok;
        else if (request == "requested")
            why = Issue::requested;
        else if (request == "expired")
            why = Issue::expired;
        else if (request == "replay")
            why = Issue::replay;
        auto r = guard.step(state(q, n), state(v, n), state(target, n), now, state_time,
                            action_time, why);
        auto output = [&](const State &s) -> py::object {
            if (!r.valid())
                return py::none();
            return array(s, n);
        };
        return py::make_tuple(label(r.mode), check(m, r.cause), check(m, r.path), output(r.q),
                              output(r.v), output(r.acceleration), output(r.stop),
                              r.acceleration_time, r.stop_time, r.fraction, r.evaluations,
                              r.latched);
    }
};
} // namespace
PYBIND11_MODULE(_core, m) {
    py::class_<Model>(m, "Model")
        .def(py::init(&make_model))
        .def_property_readonly("pairs", &Model::pair_count)
        .def("pose", [](const Model &m, const Vector &q,
                        double margin) { return check(m, m.pose(state(q, m.dof()), margin)); })
        .def("sweep",
             [](const Model &m, const Vector &a, const Vector &b, double margin, int budget) {
                 return check(m, m.sweep(state(a, m.dof()), state(b, m.dof()), margin, budget));
             })
        .def("quadratic",
             [](const Model &m, const Vector &a, const Vector &b, const Vector &c, double margin,
                int budget) {
                 return check(m, m.quadratic(state(a, m.dof()), state(b, m.dof()),
                                             state(c, m.dof()), margin, budget));
             })
        .def("forward", [](const Model &m, const Vector &q) {
            State s = state(q, m.dof());
            for (int i = 0; i < m.dof(); i++)
                if (!(std::abs(s[i]) <= 1000))
                    throw py::value_error("Invalid joint state");
            World w;
            m.forward(s, w);
            py::list result;
            for (int i = 0; i < m.capsule_count(); i++) {
                const auto &segment = w.segments[i];
                result.append(py::make_tuple(point(segment.a), point(segment.b)));
            }
            return result;
        });
    py::class_<Barrier>(m, "Barrier")
        .def(py::init([](const Model &m, double dt, double margin, double omega, double activation,
                         int iterations) {
                 return std::make_unique<Barrier>(
                     m, BarrierConfig{dt, margin, omega, activation, iterations});
             }),
             py::keep_alive<1, 2>())
        .def("project",
             [](Barrier &b, const Vector &q, const Vector &v, const Vector &a, py::object dyn) {
                 const auto &m = b.model();
                 const int n = m.dof();
                 Dynamics d;
                 if (!dyn.is_none()) {
                     auto rows = dyn.cast<py::tuple>();
                     if (rows.size() != 4)
                         throw py::value_error("Expected mass, bias, lower and upper");
                     auto mat = rows[0].cast<std::vector<Vector>>();
                     if (mat.size() != static_cast<std::size_t>(n))
                         throw py::value_error("Mass matrix has wrong shape");
                     for (int i = 0; i < n; i++)
                         d.mass[i] = state(mat[i], n);
                     d.bias = state(rows[1].cast<Vector>(), n);
                     d.lower = state(rows[2].cast<Vector>(), n);
                     d.upper = state(rows[3].cast<Vector>(), n);
                 }
                 const auto r =
                     b.project(state(q, n), state(v, n), state(a, n), dyn.is_none() ? nullptr : &d);
                 py::object out = py::none(), torque = py::none();
                 if (r.feasible()) {
                     out = array(r.acceleration, n);
                     if (!dyn.is_none())
                         torque = array(r.torque, n);
                 }
                 return py::make_tuple(label(r.status), check(m, r.cause), out, torque,
                                       r.iterations, r.rows, r.residual);
             });
    py::class_<BoundGuard>(m, "Guard")
        .def(py::init<const Model &, double, double, double, double, double, double, double, int,
                      double, double, int>(),
             py::keep_alive<1, 2>())
        .def("step", &BoundGuard::step)
        .def_property_readonly("latched", [](const BoundGuard &g) { return g.guard.latched(); })
        .def("reset",
             [](BoundGuard &g, const Vector &q, const Vector &v, double now, double stamp) {
                 return g.guard.reset(state(q, g.m.dof()), state(v, g.m.dof()), now, stamp);
             });
    m.def("distance", [](py::handle a, py::handle b, py::handle c, py::handle d) {
        const auto w = closest({vec(a), vec(b)}, {vec(c), vec(d)});
        return py::make_tuple(w.distance, point(w.a), point(w.b));
    });
}
