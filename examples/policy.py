"""Route delayed policy chunks through a guard, then simulate an inference stall."""

from stoplane import Chunk, Guard, openarm, preview

model = openarm()
q, v = model.home, (0.0,) * 14
clear = (-0.58, -0.51, -0.18, 1.42, 0.0, 0.0, 0.0, 0.23, 0.52, -0.13, 0.88, 0.0, 0.0, 0.0)
conflict = (-0.71, -0.12, 1.37, 1.11, 0.0, 0.0, 0.0, 0.98, -0.09, -0.58, 0.93, 0.0, 0.0, 0.0)
candidates = [Chunk((goal,) * 10, observed=0.0, period=0.05) for goal in (conflict, clear)]
# First observation is already 100 ms old by the time inference completes.
reports = preview(model, q, v, candidates, now=0.1, action_timeout=0.5)
for report in reports:
    print(f"candidate {report.index}, unmodified ticks {report.prefix}/{report.steps}")
chosen = candidates[reports[0].index]
guard = Guard(model, action_timeout=0.5)
last_mode = None
for i in range(100):
    now = 0.1 + 0.01 * i
    cmd = chosen.tick(guard, q, v, now=now, state_time=now)
    if not cmd.valid:
        raise RuntimeError(f"No valid command. {cmd.cause}")
    if cmd.mode != last_mode:
        print(f"{now:.2f} s   {cmd.mode}   {cmd.cause.issue}   latched={cmd.latched}")
        last_mode = cmd.mode
    q, v = cmd.q, cmd.v  # Ideal simulation. Real next state must come from feedback.
assert guard.latched and not any(v)
