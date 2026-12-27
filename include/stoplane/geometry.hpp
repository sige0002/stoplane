// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace stoplane {

struct Vec3 {
    double x{}, y{}, z{};
    Vec3 operator+(Vec3 b) const { return {x + b.x, y + b.y, z + b.z}; }
    Vec3 operator-(Vec3 b) const { return {x - b.x, y - b.y, z - b.z}; }
    Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    double dot(Vec3 b) const { return x * b.x + y * b.y + z * b.z; }
    Vec3 cross(Vec3 b) const { return {y * b.z - z * b.y, z * b.x - x * b.z, x * b.y - y * b.x}; }
    double squared() const { return dot(*this); }
    double norm() const { return std::sqrt(squared()); }
    Vec3 unit() const {
        const auto n = norm();
        if (!(n > 1e-12 && n <= 1e6))
            throw std::invalid_argument("Invalid direction");
        return *this * (1 / n);
    }
};

struct Rotation {
    Vec3 x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1}; // columns
    Vec3 operator*(Vec3 v) const { return x * v.x + y * v.y + z * v.z; }
    Rotation operator*(const Rotation &r) const { return {*this * r.x, *this * r.y, *this * r.z}; }
    static Rotation axis_angle(Vec3 a, double angle) {
        const double c = std::cos(angle), s = std::sin(angle);
        auto rotate = [&](Vec3 v) { return v * c + a.cross(v) * s + a * ((1 - c) * a.dot(v)); };
        return {rotate({1, 0, 0}), rotate({0, 1, 0}), rotate({0, 0, 1})};
    }
    static Rotation rpy(Vec3 angles) {
        return axis_angle({0, 0, 1}, angles.z) * axis_angle({0, 1, 0}, angles.y) *
               axis_angle({1, 0, 0}, angles.x);
    }
};

struct Pose {
    Vec3 xyz{};
    Rotation rotation{};
    Vec3 apply(Vec3 v) const { return xyz + rotation * v; }
    Pose operator*(const Pose &p) const { return {apply(p.xyz), rotation * p.rotation}; }
};

struct Segment {
    Vec3 a, b;
};
struct Witness {
    Vec3 a, b; // centerline points, not surface contacts
    double distance;
};

// The minimizer lies on an edge of [0,1]^2 or on the common perpendicular.
// Use a separating-axis projection for a lower bound even if a nearly
// parallel interior solution is poorly conditioned.
inline Witness closest(Segment p, Segment q) {
    const auto u = p.b - p.a, v = q.b - q.a, w = q.a - p.a;
    const double uu = u.squared(), vv = v.squared();
    auto project = [](Vec3 delta, Vec3 dir, double len2) {
        return len2 > 0 ? dir * std::clamp(delta.dot(dir) / len2, 0.0, 1.0) : Vec3{};
    };
    Witness best{p.a, q.a, std::numeric_limits<double>::infinity()};
    auto test = [&](Vec3 a, Vec3 b) {
        const double d2 = (b - a).squared();
        if (d2 < best.distance)
            best = {a, b, d2};
    };
    test(p.a, q.a + project(p.a - q.a, v, vv));
    test(p.b, q.a + project(p.b - q.a, v, vv));
    test(p.a + project(w, u, uu), q.a);
    test(p.a + project(q.b - p.a, u, uu), q.b);
    const auto n = u.cross(v);
    const auto nn = n.squared();
    if (nn > 0) {
        const double s = w.cross(v).dot(n) / nn, t = w.cross(u).dot(n) / nn;
        if (s >= 0 && s <= 1 && t >= 0 && t <= 1)
            test(p.a + u * s, q.a + v * t);
    }
    const double d = std::sqrt(best.distance);
    if (d > 1e-15) {
        const auto axis = (best.b - best.a) * (1 / d);
        best.distance =
            std::max(0., w.dot(axis) + std::min(0., v.dot(axis)) - std::max(0., u.dot(axis)));
    } else
        best.distance = 0;
    return best;
}
} // namespace stoplane
