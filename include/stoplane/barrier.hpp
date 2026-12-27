// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "model.hpp"

namespace stoplane {

// Relative-degree-two exponential barriers for acceleration-controlled joints.
struct BarrierConfig {
    double dt = .01;
    double margin = .01;
    double omega = 12;
    double activation = .12; // metres beyond the margin
    int iterations = 80;
    void validate() const {
        if (!(dt >= 1.e-6 && dt <= 1 && margin >= 0 && margin <= 100 && omega > 0 &&
              omega <= 1000 && activation > 0 && activation <= 100 && iterations >= 1 &&
              iterations <= 4096))
            throw std::invalid_argument("Invalid barrier parameters");
    }
};

// Optional instantaneous affine effort bounds. Inputs must be in Model joint order.
struct Dynamics {
    std::array<State, max_joints> mass{};
    State bias{}, lower{}, upper{};
};

struct Projection {
    State acceleration{}, torque{};
    Issue status = Issue::ok;
    Check cause{};
    int iterations = 0, rows = 0;
    double residual = 0;
    bool feasible() const { return status == Issue::ok || status == Issue::barrier; }
};

class Barrier {
    struct Motion {
        Vec3 velocity{}, omega{}, bias{}, alpha{};
    };
    struct Point {
        Vec3 p{}, velocity{}, bias{};
        std::array<Vec3, max_joints> J{};
    };
    struct Row {
        State a{};
        double b = 0, dual = 0;
        Check cause{};
    };
    const Model &m_;
    const BarrierConfig cfg_;
    std::vector<Row> rows_;
    State lower_{}, upper_{};
    double largest_ = 0;
    Projection result_;

    double dot(const State &a, const State &b) const {
        double sum = 0;
        for (int j = 0; j < m_.dof(); j++)
            sum += a[j] * b[j];
        return sum;
    }
    // a * acceleration >= b. Skip rows implied by the box.
    void add(const State &a, double b, Check cause) {
        double lo = 0, hi = 0;
        for (int j = 0; j < m_.dof(); j++) {
            const auto x = a[j] * lower_[j], y = a[j] * upper_[j];
            lo += std::min(x, y);
            hi += std::max(x, y);
        }
        if (b <= lo)
            return;
        const double norm2 = dot(a, a);
        if (!(hi >= b && norm2 > 1.e-24 && std::isfinite(norm2) && std::isfinite(b))) {
            result_.status = Issue::infeasible;
            result_.cause = cause;
            return;
        }
        const double violation = (b - dot(a, result_.acceleration)) / std::sqrt(norm2);
        if (violation > largest_ && result_.feasible()) {
            largest_ = violation;
            result_.cause = cause;
        }
        const double scale = 1. / std::sqrt(norm2);
        Row row{a, b * scale, 0, cause};
        for (int j = 0; j < m_.dof(); j++)
            row.a[j] *= scale;
        rows_.push_back(row);
    }

    void effort(const Dynamics &d) {
        for (int i = 0; i < m_.dof(); i++) {
            State minus{};
            for (int j = 0; j < m_.dof(); j++) {
                if (!(std::abs(d.mass[i][j]) <= 1.e12))
                    throw std::invalid_argument("Invalid mass");
                minus[j] = -d.mass[i][j];
            }
            if (!(std::abs(d.bias[i]) <= 1.e12 && d.lower[i] >= -1.e12 && d.upper[i] <= 1.e12 &&
                  d.lower[i] < d.upper[i]))
                throw std::invalid_argument("Invalid effort limits");
            const Check cause{Issue::barrier, infinity, i};
            add(d.mass[i], d.lower[i] - d.bias[i], cause);
            add(minus, d.bias[i] - d.upper[i], cause);
        }
    }

    void build(const World &w, const State &v) {
        std::array<Motion, max_joints> link;
        std::array<Vec3, max_joints> axes;
        for (int i = 0; i < m_.dof(); i++) {
            const auto &j = m_.joints_[i];
            const auto &frame = w.links[i];
            const auto parent = j.parent < 0 ? Motion{} : link[j.parent];
            const auto delta = frame.xyz - (j.parent < 0 ? Vec3{} : w.links[j.parent].xyz);
            axes[i] = frame.rotation * j.axis;
            const auto speed = axes[i] * v[i];
            auto &s = link[i];
            s.velocity = parent.velocity + parent.omega.cross(delta);
            s.bias = parent.bias + parent.alpha.cross(delta) +
                     parent.omega.cross(parent.omega.cross(delta));
            s.omega = parent.omega;
            s.alpha = parent.alpha;
            if (j.prismatic) {
                s.velocity = s.velocity + speed;
                s.bias = s.bias + parent.omega.cross(speed) * 2;
            } else {
                s.omega = s.omega + speed;
                s.alpha = s.alpha + parent.omega.cross(speed);
            }
        }
        auto endpoint = [&](int i, Vec3 x) {
            Point p;
            p.p = x;
            int j = m_.capsules_[i].joint;
            if (j < 0)
                return p;
            const auto &s = link[j];
            const Vec3 r = x - w.links[j].xyz;
            p.velocity = s.velocity + s.omega.cross(r);
            p.bias = s.bias + s.alpha.cross(r) + s.omega.cross(s.omega.cross(r));
            for (; j >= 0; j = m_.joints_[j].parent)
                p.J[j] = m_.joints_[j].prismatic ? axes[j] : axes[j].cross(x - w.links[j].xyz);
            return p;
        };
        const double k = cfg_.omega;
        auto constrain = [&](const Point &a, const Point &b, Vec3 n, double offset, Check cause) {
            // Freeze the separating axis at this tick. Four endpoint inequalities
            // support the full capsules, including when the closest features switch.
            const double h = n.dot(b.p - a.p) - offset;
            const double rate = n.dot(b.velocity - a.velocity);
            const double bias = n.dot(b.bias - a.bias);
            State normal{};
            for (int j = 0; j < m_.dof(); j++)
                normal[j] = n.dot(b.J[j] - a.J[j]);
            add(normal, -bias - 2 * k * rate - k * k * h, cause);
        };
        for (const auto &pair : m_.pairs_) {
            const int i = pair.first, l = pair.second;
            const auto &a = w.segments[i];
            double offset = cfg_.margin + m_.capsules_[i].radius + pair.padding;
            if (l >= m_.capsule_count()) {
                const auto &p = m_.planes_[l - m_.capsule_count()];
                const double gap =
                    std::min(p.normal.dot(a.a), p.normal.dot(a.b)) - p.offset - offset;
                if (gap > cfg_.activation)
                    continue;
                Check cause{Issue::barrier, gap + cfg_.margin, i, l};
                for (auto x : {a.a, a.b})
                    constrain(Point{}, endpoint(i, x), p.normal, offset + p.offset, cause);
                continue;
            }
            const auto &b = w.segments[l];
            const auto witness = closest(a, b);
            offset += m_.capsules_[l].radius;
            if (witness.distance - offset > cfg_.activation)
                continue;
            Check cause{Issue::barrier, witness.distance - offset + cfg_.margin, i, l};
            const auto axis = (witness.b - witness.a).unit();
            const auto a0 = endpoint(i, a.a), a1 = endpoint(i, a.b);
            const auto b0 = endpoint(l, b.a), b1 = endpoint(l, b.b);
            constrain(a0, b0, axis, offset, cause);
            if ((a.a - a.b).squared() > 0)
                constrain(a1, b0, axis, offset, cause);
            if ((b.a - b.b).squared() > 0) {
                constrain(a0, b1, axis, offset, cause);
                if ((a.a - a.b).squared() > 0)
                    constrain(a1, b1, axis, offset, cause);
            }
        }
    }

    // Euclidean projection via a dual active set (Goldfarb–Idnani).
    // Rebuild a small QR at each pivot with reorthogonalization. At most
    // dof() normals form the independent working set.
    using Active = std::array<Row *, max_joints>;
    bool direction(const Active &active, int n, State &z, State &multipliers) const {
        std::array<State, max_joints> basis, triangular;
        for (int k = 0; k <= n; k++) {
            State &p = k == n ? z : basis[k];
            if (k < n)
                p = active[k]->a;
            State &coeff = k == n ? multipliers : triangular[k];
            for (int i = 0; i < k; i++)
                coeff[i] = 0;
            for (int pass = 0; pass < 2; pass++) {
                for (int i = 0; i < k; i++) {
                    const double t = dot(basis[i], p);
                    coeff[i] += t;
                    for (int j = 0; j < m_.dof(); j++)
                        p[j] -= t * basis[i][j];
                }
            }
            if (k == n)
                break;
            coeff[k] = std::sqrt(dot(p, p));
            if (!(coeff[k] > 1.e-10))
                return false;
            for (int j = 0; j < m_.dof(); j++)
                p[j] /= coeff[k];
        }
        for (int i = n - 1; i >= 0; i--) {
            for (int j = i + 1; j < n; j++)
                multipliers[i] -= triangular[j][i] * multipliers[j];
            multipliers[i] /= triangular[i][i];
        }
        return true;
    }

    void solve(const State &nominal) {
        result_.rows = static_cast<int>(rows_.size());
        if (!result_.feasible() || largest_ <= 0)
            return;
        result_.status = Issue::barrier;
        if (rows_.empty())
            return;
        auto &x = result_.acceleration;
        // Reserve before borrowing pointers, even for a copied workspace.
        rows_.reserve(rows_.size() + 2 * m_.dof());
        Active active{};
        int n = 0;
        // Warm start with the exact projection onto the per-joint box.
        for (int j = 0; j < m_.dof(); j++) {
            for (double sign : {1., -1.}) {
                State unit{};
                unit[j] = sign;
                const double b = sign > 0 ? lower_[j] : -upper_[j];
                rows_.push_back({unit, b, 0, {Issue::barrier, infinity, j}});
                auto &row = rows_.back();
                if (sign * (x[j] - nominal[j]) > 0) {
                    row.dual = sign * (x[j] - nominal[j]);
                    active[n++] = &row;
                }
            }
        }
        constexpr double tolerance = 1.e-9;
        Row *entering = nullptr;
        for (int pivot = 1; pivot <= cfg_.iterations; pivot++) {
            result_.iterations = pivot;
            if (!entering) {
                result_.residual = 0;
                for (auto &r : rows_) {
                    const double violation = r.b - dot(r.a, x);
                    if (violation > result_.residual) {
                        result_.residual = violation;
                        entering = &r;
                    }
                }
                if (result_.residual <= tolerance) {
                    // Enforce the exact box and recheck every retained constraint.
                    State stationarity{};
                    for (int j = 0; j < m_.dof(); j++) {
                        x[j] = std::clamp(x[j], lower_[j], upper_[j]);
                        stationarity[j] = x[j] - nominal[j];
                    }
                    for (int i = 0; i < n; i++)
                        for (int j = 0; j < m_.dof(); j++)
                            stationarity[j] -= active[i]->dual * active[i]->a[j];
                    result_.residual = 0;
                    for (const auto &r : rows_)
                        result_.residual = std::max(result_.residual, r.b - dot(r.a, x));
                    if (!(dot(stationarity, stationarity) <= 1.e-12 && result_.residual <= 1.e-8))
                        result_.status = Issue::iteration_limit;
                    return;
                }
            }
            State z = entering->a, r{};
            if (!direction(active, n, z, r))
                break;

            // Increase the new multiplier, keeping active equalities tight.
            double dual_step = infinity;
            int drop = -1;
            for (int i = 0; i < n; i++) {
                if (r[i] > 1.e-12 && active[i]->dual / r[i] < dual_step) {
                    dual_step = active[i]->dual / r[i];
                    drop = i;
                }
            }
            const double norm2 = dot(z, z);
            const bool independent = n < m_.dof() && norm2 > 1.e-20;
            const double primal_step =
                independent ? std::max(0., entering->b - dot(entering->a, x)) / norm2 : infinity;
            const double step = std::min(primal_step, dual_step);
            if (!std::isfinite(step)) {
                // Numerically dependent rows and no permissible multiplier pivot.
                // Avoid claiming mathematical infeasibility from a rank threshold.
                break;
            }
            if (independent)
                for (int j = 0; j < m_.dof(); j++)
                    x[j] += step * z[j];
            for (int i = 0; i < n; i++)
                active[i]->dual = std::max(0., active[i]->dual - step * r[i]);
            entering->dual += step;
            if (primal_step <= dual_step) {
                active[n++] = entering;
                entering = nullptr;
            } else {
                active[drop]->dual = 0;
                active[drop] = active[--n];
            }
        }
        result_.status = Issue::iteration_limit;
    }

  public:
    explicit Barrier(const Model &m, BarrierConfig cfg = {}) : m_(m), cfg_(cfg) {
        cfg_.validate();
        rows_.reserve(4 * m_.pair_count() + 4 * m_.dof());
    }
    Barrier(Model &&, BarrierConfig = {}) = delete;
    Barrier(const Barrier &src) : Barrier(src.m_, src.cfg_) {}
    const Model &model() const { return m_; }
    Projection project(const State &q, const State &v, const State &nominal,
                       const Dynamics *d = nullptr) {
        const auto check = m_.pose(q, cfg_.margin);
        if (!check.ok())
            return {{}, {}, check.issue, check};
        rows_.clear();
        result_ = {};
        largest_ = 0;
        for (int i = 0; i < m_.dof(); i++) {
            const auto &j = m_.joints_[i];
            if (!(std::abs(v[i]) <= j.speed && std::abs(nominal[i]) <= 1.e9))
                return {{}, {}, Issue::invalid_state, {Issue::invalid_state, -infinity, i}};
            const double k = cfg_.omega;
            lower_[i] = std::max({-j.acceleration, (-j.speed - v[i]) / cfg_.dt,
                                  -2 * k * v[i] - k * k * (q[i] - j.lower - j.error)});
            upper_[i] = std::min({j.acceleration, (j.speed - v[i]) / cfg_.dt,
                                  -2 * k * v[i] + k * k * (j.upper - j.error - q[i])});
            if (lower_[i] > upper_[i])
                return {{}, {}, Issue::infeasible, {Issue::barrier, infinity, i}};
            result_.acceleration[i] = std::clamp(nominal[i], lower_[i], upper_[i]);
            const double violation = std::abs(nominal[i] - result_.acceleration[i]);
            if (violation > std::max(1.e-10, largest_)) {
                largest_ = violation;
                result_.cause = {Issue::barrier, infinity, i};
            }
        }
        World w;
        m_.forward(q, w);
        build(w, v);
        if (d)
            effort(*d);
        solve(nominal);
        if (d && result_.feasible()) {
            for (int i = 0; i < m_.dof(); i++) {
                const double tau = d->bias[i] + dot(d->mass[i], result_.acceleration);
                if (!(tau >= d->lower[i] - 1.e-7 && tau <= d->upper[i] + 1.e-7)) {
                    result_.status = Issue::iteration_limit;
                    result_.cause = {Issue::barrier, infinity, i};
                    break;
                }
                result_.torque[i] = tau;
            }
        }
        return result_;
    }
};
} // namespace stoplane
