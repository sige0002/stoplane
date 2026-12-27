// SPDX-License-Identifier: Apache-2.0
// A single slide approaches a fixed stop. No actuators or external dependencies.
#include <iostream>
#include <stoplane/guard.hpp>

int main() {
    using namespace stoplane;
    Joint slide{"rail", -1, {}, {}, {1, 0, 0}, -1, 1, 1.2, 4, true};
    Model model({slide}, {{"tool", 0, {}, {}, .04}, {"post", -1, {.55, 0, 0}, {.55, 0, 0}, .06}});
    Guard guard(model);
    State q{}, v{}, target{.9};
    for (int k = 0; k < 150; k++) {
        const double t = k * .01;
        auto cmd = guard.step(q, v, target, t, t, t);
        if (!cmd.valid()) {
            std::cerr << "No reference available. " << label(cmd.cause.issue) << '\n';
            return 1;
        }
        // Ideal simulation only. In a controller observe the plant again.
        q = cmd.q;
        v = cmd.v;
        if (k % 10 == 0)
            std::cout << t << " s   " << label(cmd.mode) << "   q=" << q[0]
                      << " m   stop=" << cmd.stop[0] << " m\n";
    }
    return q[0] > .3 && q[0] < .44 && std::abs(v[0]) < .01 ? 0 : 1;
}
