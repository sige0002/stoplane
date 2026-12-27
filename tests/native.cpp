// SPDX-License-Identifier: Apache-2.0
#include <cstdlib>
#include <iostream>
#include <new>
#include <random>
#include <stoplane/guard.hpp>

using namespace stoplane;
static bool prohibit_allocations = false;
void *operator new(std::size_t n) {
    if (prohibit_allocations)
        std::abort();
    if (void *p = std::malloc(n ? n : 1))
        return p;
    throw std::bad_alloc();
}
void operator delete(void *p) noexcept {
    std::free(p);
}
void operator delete(void *p, std::size_t) noexcept {
    std::free(p);
}
static void require(bool condition) {
    if (!condition)
        std::abort();
}

int main() {
    Joint slide{"linear", -1, {}, {}, {1, 0, 0}, -2., 2., 1.5, 4., true};
    Model m({slide}, {{"tool", 0, {}, {}, .1}, {"fixed", -1, {.8, 0, 0}, {.8, 0, 0}, .1}});
    require(m.dof() == 1 && m.pair_count() == 1);
    require(m.sweep(State{0}, State{1.5}).issue == Issue::clearance);
    require(m.pose(State{.59}, .01).issue == Issue::clearance);
    require(m.quadratic(State{0}, State{5}, State{0}).issue == Issue::position);
    Guard g(m);
    Barrier barrier(m);
    State q{}, v{};
    std::mt19937 rng(94);
    std::uniform_real_distribution<double> target(-.2, 1.2);
    prohibit_allocations = true;
    for (int i = 0; i < 5000; i++) {
        double now = i * .01;
        auto r = g.step(q, v, State{target(rng)}, now, now, now);
        require(r.valid() && r.path.ok() && r.path.gap > .01);
        require(r.q[0] < .59 && r.stop[0] < .59 && std::abs(r.v[0]) <= 1.5);
        require(std::abs(r.acceleration[0]) <= 4. + 1.e-10);
        v = r.v;
        q = r.q;
    }
    Dynamics d;
    d.mass[0][0] = 2.;
    d.bias[0] = 1;
    d.lower[0] = -3.;
    d.upper[0] = 4.;
    auto u = barrier.project(State{}, State{}, State{2.}, &d);
    require(u.feasible() && std::abs(u.torque[0] - 4.) < 1.e-8);
    prohibit_allocations = false;
    std::cout << "5000 heap-free servo calls and one effort projection verified\n";
}
