// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "barrier.hpp"

namespace stoplane {
struct Config {
    double dt = .01;     // seconds per reference
    double margin = .01; // metres between padded surfaces
    double coast = .02;  // constant-speed reserve before a backup stop
    double gain = 8;     // position feedback, 1/s
    double action_timeout = .15;
    double state_timeout = .02;
    double tracking_limit = .05;
    int budget = 127;  // maximum midpoint evaluations per curve
    double omega = 12; // set to 0 to disable the CBF proposal
    double activation = .12;
    int iterations = 80;
    void validate() const {
        if (!(dt >= 1e-6 && dt <= 1 && margin >= 0 && margin <= 100 && coast >= 0 && coast <= 10 &&
              gain > 0 && gain * dt <= 1 && action_timeout > 0 && action_timeout <= 3600 &&
              state_timeout >= 0 && state_timeout <= 1 && tracking_limit > 0 &&
              tracking_limit <= 1000 && budget > 0 && budget <= 8191 && omega >= 0))
            throw std::invalid_argument("Invalid servo limits, timing, gain*dt or check budget");
    }
};

enum class Mode { track, filter, limit, brake, fault };
inline const char *label(Mode mode) {
    switch (mode) {
    case Mode::track:
        return "track";
    case Mode::filter:
        return "filter";
    case Mode::limit:
        return "limit";
    case Mode::brake:
        return "brake";
    case Mode::fault:
        return "fault";
    }
    return "fault";
}

struct Command {
    Mode mode = Mode::fault;
    Check cause{}, path{};
    State q{}, v{}, acceleration{}, stop{};
    double acceleration_time = 0, stop_time = 0, fraction = 0;
    int evaluations = 0;
    bool latched = false;
    bool valid() const { return mode != Mode::fault; }
};

// One instance per stream. The referenced model must outlive the guard.
class Guard {
    const Model &model_;
    const Config cfg_;
    Barrier barrier_;
    double last_time_ = -infinity, last_sensor_ = -infinity, last_action_ = -infinity,
           reset_time_ = -infinity;
    // Never roll back the restart epoch, even after a malformed packet.
    double observed_time_ = -infinity;
    State expected_{};
    bool tracking_ = false, failed_ = false;
    Check latch_{};

    double duration(const State &v) const {
        double t = 0;
        for (int j = 0; j < model_.dof(); j++)
            t = std::max(t, std::abs(v[j]) / model_.joint(j).acceleration);
        return t;
    }
    Command fault(Check why, int evaluations = 0) {
        failed_ = true;
        latch_ = why;
        Command out;
        out.cause = why;
        out.evaluations = evaluations;
        out.latched = true;
        return out;
    }
    Command issue(Command out) {
        expected_ = out.q;
        tracking_ = true;
        out.latched = !latch_.ok();
        return out;
    }
    Command brake(const State &q, const State &v, Check cause, int evaluations) {
        Command out;
        out.mode = Mode::brake;
        out.cause = cause;
        const double t = duration(v), h = std::min(cfg_.dt, t);
        out.stop_time = t;
        out.acceleration_time = h;
        for (int j = 0; j < model_.dof(); j++) {
            out.stop[j] = q[j] + .5 * t * v[j];
            out.acceleration[j] = t > 0 ? -v[j] / t : 0;
            out.q[j] = h == t ? out.stop[j] : q[j] + h * (v[j] + .5 * h * out.acceleration[j]);
            out.v[j] = h == t ? 0 : v[j] + h * out.acceleration[j];
        }
        // All axes use the same time-to-rest, so the geometric path is a line.
        out.path = model_.sweep(q, out.stop, cfg_.margin, cfg_.budget);
        out.evaluations = evaluations + out.path.evaluations;
        if (!out.path.ok())
            return fault(out.path, out.evaluations);
        return issue(out);
    }
    Check measured(const State &q, const State &v, double now, double stamp) const {
        if (!std::isfinite(now) || !std::isfinite(stamp) || stamp > now)
            return {Issue::clock};
        if (now - stamp > cfg_.state_timeout)
            return {Issue::stale_state};
        for (int j = 0; j < model_.dof(); j++) {
            if (!std::isfinite(v[j]))
                return {Issue::invalid_state, -infinity, j};
            if (std::abs(v[j]) > model_.joint(j).speed)
                return {Issue::speed, -infinity, j};
        }
        return model_.pose(q, cfg_.margin);
    }

  public:
    explicit Guard(const Model &model, Config config = {})
        : model_(model), cfg_(config),
          barrier_(model, {config.dt, config.margin, config.omega == 0 ? 12 : config.omega,
                           config.activation, config.iterations}) {
        cfg_.validate();
    }
    Guard(Model &&, Config = {}) = delete;
    bool latched() const { return !latch_.ok(); }

    // Explicit operator action. No trajectory starts here. A new observation is required.
    bool reset(const State &q, const State &v, double now, double state_stamp) {
        const double prior = observed_time_;
        if (std::isfinite(now))
            observed_time_ = std::max(now, prior);
        if (now <= prior || state_stamp <= prior || !measured(q, v, now, state_stamp).ok())
            return false;
        for (int j = 0; j < model_.dof(); j++)
            if (std::abs(v[j]) > 1e-6)
                return false;
        tracking_ = failed_ = false;
        latch_ = {};
        last_time_ = reset_time_ = now;
        last_sensor_ = state_stamp;
        last_action_ = -infinity;
        return true;
    }

    Command step(const State &q, const State &v, const State &target, double now,
                 double state_stamp, double action_stamp, Issue stop_request = Issue::ok) {
        const double prior = observed_time_;
        if (std::isfinite(now))
            observed_time_ = std::max(now, prior);
        if (failed_)
            return fault(latch_);
        const auto current = measured(q, v, now, state_stamp);
        if (!current.ok())
            return fault(current, current.evaluations);
        if (now < prior || now <= last_time_ || state_stamp <= last_sensor_ ||
            state_stamp <= reset_time_)
            return fault({Issue::clock});
        const int count = current.evaluations;
        Check why;
        if (stop_request != Issue::ok)
            why = {stop_request};
        else if (tracking_ && (now - last_time_ > cfg_.dt * 1.5 || now - last_time_ < cfg_.dt * .5))
            why = {Issue::clock};
        else if (!std::isfinite(action_stamp) || action_stamp > now)
            why = {Issue::clock};
        else if (action_stamp < last_action_ || action_stamp <= reset_time_)
            why = {Issue::replay};
        else if (now - action_stamp > cfg_.action_timeout)
            why = {Issue::stale_target};
        last_time_ = now;
        last_sensor_ = state_stamp;
        if (why.ok()) {
            last_action_ = action_stamp;
            for (int j = 0; j < model_.dof(); j++) {
                const auto &joint = model_.joint(j);
                if (!std::isfinite(target[j]) || target[j] < joint.lower ||
                    target[j] > joint.upper) {
                    why = {Issue::invalid_target, -infinity, j};
                    break;
                }
                if (tracking_ && std::abs(q[j] - expected_[j]) > cfg_.tracking_limit) {
                    why = {Issue::tracking, -infinity, j};
                    break;
                }
            }
        }
        if (latch_.ok() && !why.ok())
            latch_ = why;
        if (latched())
            return brake(q, v, latch_, count);

        const double dt = cfg_.dt, T = duration(v);
        State nominal{}, slow{}, control{};
        for (int j = 0; j < model_.dof(); j++) {
            const auto &joint = model_.joint(j);
            const double e = target[j] - q[j], a = joint.acceleration;
            const double s = e < 0 ? -1. : 1.;
            // Reserve enough distance for a bounded deceleration after this tick.
            const double b = .5 * dt * a;
            const double cap =
                std::sqrt(b * b + 2 * a * std::max(0., std::abs(e) - .5 * dt * s * v[j])) - b;
            const double desired = s * std::min({joint.speed, cfg_.gain * std::abs(e), cap});
            nominal[j] = std::clamp(desired, v[j] - dt * a, v[j] + dt * a);
            slow[j] = T <= dt ? 0 : v[j] * (1 - dt / T);
            control[j] = q[j] + .5 * dt * v[j];
        }

        int evaluations = count;
        Check blocked;
        if (cfg_.omega > 0) {
            State acceleration{};
            for (int j = 0; j < model_.dof(); j++)
                acceleration[j] = (nominal[j] - v[j]) / dt;
            auto proposal = barrier_.project(q, v, acceleration);
            evaluations += 1;
            if (!proposal.feasible()) {
                proposal.cause.issue = proposal.status;
                return brake(q, v, proposal.cause, evaluations);
            }
            if (proposal.status == Issue::barrier) {
                blocked = proposal.cause;
                for (int j = 0; j < model_.dof(); j++) {
                    const double limit = model_.joint(j).speed;
                    nominal[j] = std::clamp(v[j] + dt * proposal.acceleration[j], -limit, limit);
                }
            }
        }
        // Each alternative is checked independently. Feasibility need not be monotonic.
        for (double f : {1., .5, .25, .125, .0625, .03125}) {
            Command out;
            out.mode = f == 1 ? (blocked.ok() ? Mode::track : Mode::filter) : Mode::limit;
            out.cause = blocked;
            out.acceleration_time = dt;
            out.fraction = f;
            for (int j = 0; j < model_.dof(); j++) {
                out.v[j] = f * nominal[j] + (1 - f) * slow[j];
                out.acceleration[j] = (out.v[j] - v[j]) / dt;
                out.q[j] = q[j] + .5 * dt * (v[j] + out.v[j]);
            }
            auto path = model_.quadratic(q, control, out.q, cfg_.margin, cfg_.budget);
            evaluations += path.evaluations;
            if (path.ok()) {
                const double t = duration(out.v);
                out.stop_time = dt + cfg_.coast + t;
                for (int j = 0; j < model_.dof(); j++)
                    out.stop[j] = out.q[j] + (cfg_.coast + .5 * t) * out.v[j];
                auto tail = model_.sweep(out.q, out.stop, cfg_.margin, cfg_.budget);
                evaluations += tail.evaluations;
                if (!tail.ok() || tail.gap < path.gap)
                    path = tail;
            }
            if (path.ok()) {
                out.path = path;
                out.evaluations = evaluations;
                return issue(out);
            }
            if (f == 1)
                blocked = path;
        }
        // A geometric intervention can recover on a new retreat target.
        return brake(q, v, blocked, evaluations);
    }
};
} // namespace stoplane
