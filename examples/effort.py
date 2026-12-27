"""Check a local acceleration request and, separately, a simulated powered stop.

Requires QDDstop. This script has no hardware interface.
"""

import numpy as np
from qddstop import load_scene
from stoplane import Barrier, Dynamics, Model, audit, openarm


def main():
    scene = load_scene()
    robot = scene.robot
    geometry = openarm()
    if robot.names != geometry.names:
        raise ValueError("Reorder all states, limits and both matrix axes before proceeding")

    # Use the scenario's acceleration caps for this experiment. Retain the
    # geometry preset's more conservative speed limits and check the input.
    spec = geometry.spec
    for joint, value in zip(spec["joints"], scene.limits.acceleration, strict=True):
        joint["acceleration"] = float(value)
    model = Model(spec)
    q, v = scene.q, scene.v
    dyn = robot.dynamics(q, v)
    peak = np.minimum(robot.effort, scene.limits.effort)
    limits = Dynamics(dyn.mass.tolist(), dyn.bias, -peak, peak)

    # A policy proposes fixed damping. The local barrier only has the
    # instantaneous effort box, so check the separate power budget too.
    nominal = -25.0 * v
    requested = dyn.mass @ nominal + dyn.bias
    print(f"Peak effort ratio before projection   {max(abs(requested) / peak):.3f}")
    p = Barrier(model, dt=scene.dt).project(q, v, nominal, dynamics=limits)
    if not p.feasible:
        raise RuntimeError((p.status, p.cause))
    tau = np.asarray(p.torque)
    np.testing.assert_allclose(robot.acceleration(q, v, tau), p.acceleration, atol=1e-9, rtol=0)
    print(f"Peak effort ratio after projection    {max(abs(tau) / peak):.3f}")
    watts = np.maximum(0, -tau * v).sum()
    cap = scene.limits.absorption_w
    print(f"Gross mechanical absorption           {watts:.2f} W (budget {cap:.2f} W)")
    if watts > cap:
        print("Reject the projected request. The power budget is exceeded.")

    # Start a new simulation at the original state with the original held
    # torque. Do not feed a rejected request into the braking experiment.
    trace = scene.run()
    if trace.fault or trace.hold_s is None:
        raise RuntimeError(trace.fault or "No sustained hold")
    check = audit(model, trace.q, times=trace.time)
    if not check.ok:
        raise RuntimeError(check)
    print(f"Independent QDDstop simulation        {trace.hold_s * 1000:.0f} ms to powered hold")
    print(
        f"Linear interpolation of {check.samples} samples   {check.result.gap * 1000:.2f} mm gap bound"
    )


if __name__ == "__main__":
    main()
