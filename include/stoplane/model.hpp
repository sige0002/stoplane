// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "geometry.hpp"
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace stoplane {
constexpr int max_joints = 32;
constexpr int max_shapes = 64;
using State = std::array<double, max_joints>;
constexpr double infinity = std::numeric_limits<double>::infinity();

struct Joint {
    std::string name;
    int parent = -1;
    Vec3 xyz{}, rpy{}, axis{0, 0, 1};
    double lower{}, upper{}, speed{}, acceleration{};
    bool prismatic = false;
    double error = 0; // joint tracking envelope
};

struct Capsule {
    std::string name;
    int joint = -1;
    Vec3 a{}, b{};
    double radius{};
};

struct Plane {
    std::string name;
    Vec3 normal{0, 0, 1}; // permitted half-space is n dot x >= offset, normalized n
    double offset{};
};

enum class Issue {
    ok,
    invalid_state,
    position,
    speed,
    clearance,
    unresolved,
    invalid_target,
    stale_target,
    stale_state,
    clock,
    tracking,
    requested,
    expired,
    replay,
    barrier,
    infeasible,
    iteration_limit
};

inline const char *label(Issue i) {
    switch (i) {
#define STOPLANE_CASE(x)                                                                           \
    case Issue::x:                                                                                 \
        return #x
        STOPLANE_CASE(ok);
        STOPLANE_CASE(invalid_state);
        STOPLANE_CASE(position);
        STOPLANE_CASE(speed);
        STOPLANE_CASE(clearance);
        STOPLANE_CASE(unresolved);
        STOPLANE_CASE(invalid_target);
        STOPLANE_CASE(stale_target);
        STOPLANE_CASE(stale_state);
        STOPLANE_CASE(clock);
        STOPLANE_CASE(tracking);
        STOPLANE_CASE(requested);
        STOPLANE_CASE(expired);
        STOPLANE_CASE(replay);
        STOPLANE_CASE(barrier);
        STOPLANE_CASE(infeasible);
        STOPLANE_CASE(iteration_limit);
#undef STOPLANE_CASE
    }
    return "unknown";
}

struct Check {
    Issue issue = Issue::ok;
    double gap = infinity;       // lower bound on accepted intervals, witness on violation
    int first = -1, second = -1; // shape IDs or the offending joint ID
    double u = 0;                // parameter of the witness / limiting interval midpoint
    int evaluations = 0;
    bool ok() const { return issue == Issue::ok; }
};
struct World {
    std::array<Pose, max_joints> links;
    std::array<Segment, max_shapes> segments;
};

// Immutable after construction. Scratch storage belongs to the caller's stack.
class Model {
    friend class Barrier;
    struct Data {
        State reach{};
        std::array<bool, max_joints> ancestor{};
    };
    struct Pair {
        int first, second, count = 0;
        std::array<int, max_joints> indices{};
        State weight{};
        double padding = 0;
    };
    std::vector<Joint> joints_;
    std::vector<Capsule> capsules_;
    std::vector<Plane> planes_;
    std::vector<Pair> pairs_;
    std::array<Pose, max_joints> origins_{};

    static void require(bool ok, const char *why) {
        if (!ok)
            throw std::invalid_argument(why);
    }
    Data bounds(const Capsule &cap) const {
        Data data;
        double arm = std::max(cap.a.norm(), cap.b.norm());
        for (int j = cap.joint; j >= 0; j = joints_[j].parent) {
            const auto &joint = joints_[j];
            data.ancestor[j] = true;
            data.reach[j] = joint.prismatic ? 1 : arm;
            arm += joint.xyz.norm();
            if (joint.prismatic)
                arm += std::max(std::abs(joint.lower), std::abs(joint.upper));
        }
        return data;
    }

    // A pair proved clear on a parent interval need not be checked again in
    // either child. Carry forward its lower bound for the final report.
    struct Pending {
        std::array<std::uint16_t, max_shapes *(max_shapes - 1) / 2> index;
        int size = 0;
        Check clear{};
    };
    Check geometry(const State &q, const State &deviation, double margin,
                   const Pending *input = nullptr, Pending *output = nullptr) const {
        World w;
        forward(q, w);
        Check best;
        best.evaluations = 1;
        const int count = input ? input->size : pair_count();
        for (int pindex = 0; pindex < count; pindex++) {
            const int id = input ? input->index[pindex] : pindex;
            const Pair &pair = pairs_[id];
            const int i = pair.first, k = pair.second;
            const auto &p = w.segments[i];
            double distance;
            if (k < capsule_count()) {
                distance = closest(p, w.segments[k]).distance - capsules_[k].radius;
            } else {
                const auto &plane = planes_[k - capsule_count()];
                distance = std::min(p.a.dot(plane.normal), p.b.dot(plane.normal)) - plane.offset;
            }
            const double gap = distance - capsules_[i].radius - pair.padding;
            if (!std::isfinite(gap))
                return {Issue::invalid_state, -infinity, i, k, 0, 1};
            double lower = gap;
            for (int j = 0; j < pair.count; j++)
                lower -= pair.weight[j] * deviation[pair.indices[j]];
            // Reserve numerical slack. Uncertainty already consumes the pair's margin.
            constexpr double slack = 1.e-9;
            if (output) {
                if (lower <= margin + slack)
                    output->index[output->size++] = static_cast<std::uint16_t>(id);
                else if (lower < output->clear.gap)
                    output->clear = {Issue::ok, lower, i, k};
            }
            if (gap <= margin + slack) {
                if (best.issue != Issue::clearance || gap < best.gap)
                    best = {Issue::clearance, gap, i, k, 0, 1};
            } else if (best.issue != Issue::clearance && lower < best.gap) {
                best = {lower <= margin + slack ? Issue::unresolved : Issue::ok, lower, i, k, 0, 1};
            }
        }
        return best;
    }

    // de Casteljau split. Each coordinate stays in its control-point hull.
    Check interval(const State &a, const State &b, const State &c, double margin, int depth,
                   int &remaining, double lo, double hi, const Pending *input = nullptr) const {
        if (remaining <= 0)
            return {Issue::unresolved, -infinity, -1, -1, (lo + hi) * .5};
        --remaining;
        State ab{}, bc{}, mid{}, dev{};
        for (int j = 0; j < dof(); j++) {
            ab[j] = (a[j] + b[j]) * .5;
            bc[j] = (b[j] + c[j]) * .5;
            mid[j] = (ab[j] + bc[j]) * .5;
            dev[j] = std::max(
                {std::abs(a[j] - mid[j]), std::abs(b[j] - mid[j]), std::abs(c[j] - mid[j])});
        }
        Pending pending;
        auto here = geometry(mid, dev, margin, input, &pending);
        here.u = (lo + hi) * .5;
        if (here.issue != Issue::unresolved || depth == 0 || remaining < 2)
            return here;
        auto left = interval(a, ab, mid, margin, depth - 1, remaining, lo, here.u, &pending);
        if (!left.ok())
            return left;
        auto right = interval(mid, bc, c, margin, depth - 1, remaining, here.u, hi, &pending);
        if (!right.ok())
            return right;
        pending.clear.u = here.u;
        const auto &tightest = left.gap < right.gap ? left : right;
        return pending.clear.gap < tightest.gap ? pending.clear : tightest;
    }

  public:
    using Exclusions = std::vector<std::pair<std::string, std::string>>;
    Model(std::vector<Joint> joints, std::vector<Capsule> capsules, std::vector<Plane> planes = {},
          const Exclusions &ignore = {})
        : joints_(std::move(joints)), capsules_(std::move(capsules)), planes_(std::move(planes)) {
        require(!joints_.empty() && joints_.size() <= max_joints, "Expected 1..32 joints");
        require(!capsules_.empty() && capsules_.size() + planes_.size() <= max_shapes,
                "Expected a capsule and at most 64 shapes");
        for (int i = 0; i < dof(); i++) {
            auto &j = joints_[i];
            require(!j.name.empty() && j.parent >= -1 && j.parent < i,
                    "Invalid joint name or parent order");
            for (int k = 0; k < i; k++)
                require(j.name != joints_[k].name, "Duplicate joint name");
            require(j.xyz.norm() <= 100 && j.rpy.norm() <= 100, "Invalid joint origin");
            require(j.lower >= -1000 && j.upper <= 1000 && j.error >= 0 &&
                        j.lower + j.error < j.upper - j.error,
                    "Invalid joint bounds or error");
            require(j.speed > 0 && j.speed <= 1000 && j.acceleration >= 1e-6 &&
                        j.acceleration <= 1e6,
                    "Invalid speed or acceleration");
            j.axis = j.axis.unit();
            origins_[i] = {j.xyz, Rotation::rpy(j.rpy)};
        }
        std::array<Data, max_shapes> data{};
        for (int i = 0; i < capsule_count(); i++) {
            const auto &c = capsules_[i];
            require(c.joint >= -1 && c.joint < dof() && c.a.norm() <= 100 && c.b.norm() <= 100 &&
                        c.radius > 0 && c.radius <= 100,
                    "Invalid capsule");
            data[i] = bounds(c);
        }
        for (auto &p : planes_) {
            p.normal = p.normal.unit();
            require(std::abs(p.offset) <= 1000, "Invalid plane offset");
        }
        auto find = [&](const std::string &s) {
            for (int i = 0; i < shape_count(); i++)
                if (shape_name(i) == s)
                    return i;
            return -1;
        };
        for (int i = 0; i < shape_count(); i++)
            require(!shape_name(i).empty() && find(shape_name(i)) == i,
                    "Empty or duplicate shape name");
        bool excluded[max_shapes][max_shapes]{};
        for (const auto &e : ignore) {
            const int i = find(e.first), k = find(e.second);
            require(i >= 0 && k >= 0 && i != k, "Unknown or repeated shape in ignore");
            excluded[i][k] = excluded[k][i] = true;
        }
        for (int i = 0; i < capsule_count(); i++) {
            for (int k = i + 1; k < shape_count(); k++) {
                int other = k < capsule_count() ? capsules_[k].joint : -1;
                if (capsules_[i].joint == other || excluded[i][k])
                    continue;
                Pair pair{i, k};
                // A shared upstream motion is a rigid transformation of both shapes.
                for (int j = 0; j < dof(); j++) {
                    if (data[i].ancestor[j] == data[k].ancestor[j])
                        continue;
                    const double r = data[i].reach[j] + data[k].reach[j];
                    pair.weight[pair.count] = r;
                    pair.indices[pair.count++] = j;
                    pair.padding += r * joints_[j].error;
                }
                pairs_.push_back(pair);
            }
        }
        require(!pairs_.empty(), "Model has no monitored pairs");
    }
    int dof() const { return static_cast<int>(joints_.size()); }
    int capsule_count() const { return static_cast<int>(capsules_.size()); }
    int shape_count() const { return capsule_count() + static_cast<int>(planes_.size()); }
    int pair_count() const { return static_cast<int>(pairs_.size()); }
    const Joint &joint(int i) const { return joints_.at(i); }
    const Capsule &capsule(int i) const { return capsules_.at(i); }
    const std::string &shape_name(int i) const {
        return i < capsule_count() ? capsules_.at(i).name : planes_.at(i - capsule_count()).name;
    }
    void forward(const State &q, World &w) const {
        for (int i = 0; i < dof(); i++) {
            const auto &j = joints_[i];
            auto pose = origins_[i];
            if (j.parent >= 0)
                pose = w.links[j.parent] * pose;
            if (j.prismatic)
                pose.xyz = pose.apply(j.axis * q[i]);
            else
                pose.rotation = pose.rotation * Rotation::axis_angle(j.axis, q[i]);
            w.links[i] = pose;
        }
        for (int i = 0; i < capsule_count(); i++) {
            const auto &c = capsules_[i];
            auto p = c.joint < 0 ? Pose{} : w.links[c.joint];
            w.segments[i] = {p.apply(c.a), p.apply(c.b)};
        }
    }
    Check position(const State &q) const {
        for (int i = 0; i < dof(); i++) {
            const auto &j = joints_[i];
            if (!std::isfinite(q[i]))
                return {Issue::invalid_state, -infinity, i};
            if (q[i] < j.lower + j.error || q[i] > j.upper - j.error)
                return {Issue::position, -infinity, i};
        }
        return {};
    }
    Check pose(const State &q, double margin = 0) const {
        require(margin >= 0 && margin <= 100, "Invalid margin");
        auto result = position(q);
        return result.ok() ? geometry(q, State{}, margin) : result;
    }
    Check quadratic(const State &a, const State &b, const State &c, double margin = 0,
                    int budget = 127) const {
        require(margin >= 0 && margin <= 100 && budget > 0 && budget <= 8191,
                "Invalid margin or budget");
        auto start = position(a), end = position(c);
        if (!start.ok())
            return start;
        if (!end.ok()) {
            end.u = 1;
            return end;
        }
        for (int j = 0; j < dof(); j++) {
            if (!std::isfinite(b[j]) || std::abs(b[j]) > 1e6)
                return {Issue::invalid_state, -infinity, j};
            // Check an interior reversal analytically, even in an obstacle-free region.
            const double d0 = b[j] - a[j], d1 = c[j] - b[j];
            if ((d0 < 0 && d1 > 0) || (d0 > 0 && d1 < 0)) {
                const double t = d0 / (d0 - d1);
                const double x = a[j] + t * d0;
                const auto &joint = joints_[j];
                if (x < joint.lower + joint.error || x > joint.upper - joint.error)
                    return {Issue::position, -infinity, j, -1, t};
            }
        }
        int left = budget;
        auto result = interval(a, b, c, margin, 12, left, 0, 1);
        result.evaluations = budget - left;
        return result;
    }
    Check sweep(const State &a, const State &b, double margin = 0, int budget = 127) const {
        State mid{};
        for (int i = 0; i < dof(); i++)
            mid[i] = (a[i] + b[i]) * .5;
        return quadratic(a, mid, b, margin, budget);
    }
};
} // namespace stoplane
