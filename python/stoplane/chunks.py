"""Timestamped absolute joint targets for asynchronous policies."""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

from .control import Command, Guard, Values, _time, _vector
from .model import Model, Vector


@dataclass(frozen=True, slots=True)
class Chunk:
    """A full prediction, indexed from the observation or a later scheduled start.

    Row i applies over [start + i*period, start + (i+1)*period).
    The watchdog always uses observed, including after future scheduling.
    """

    targets: tuple[Values, ...]
    observed: float
    period: float
    start: float | None = None

    def __post_init__(self):
        observed = _time(self.observed)
        period = _time(self.period)
        start = observed if self.start is None else _time(self.start)
        if not (
            math.isfinite(observed)
            and math.isfinite(start)
            and observed <= start
            and 1.0e-6 <= period <= 10.0
            and start + period > start
        ):
            raise ValueError("Invalid chunk times")
        rows = tuple(map(_vector, self.targets))
        if not rows or not rows[0] or any(len(row) != len(rows[0]) for row in rows):
            raise ValueError("Expected nonempty rectangular targets")
        object.__setattr__(self, "targets", rows)
        object.__setattr__(self, "observed", observed)
        object.__setattr__(self, "period", period)
        object.__setattr__(self, "start", start)

    def index(self, now: float) -> int | None:
        now = _time(now)
        if (
            not math.isfinite(now)
            or now < self.start
            or now >= self.start + len(self.targets) * self.period
        ):
            return None
        # Adjust the quotient at exact scheduling boundaries, including large epochs.
        i = min(len(self.targets) - 1, int((now - self.start) / self.period))
        if i > 0 and self.start + i * self.period > now:
            i -= 1
        if i + 1 < len(self.targets) and self.start + (i + 1) * self.period <= now:
            i += 1
        return i

    def tick(self, guard: Guard, q: Vector, v: Vector, *, now: float, state_time: float) -> Command:
        """Expired chunks request a latched brake. Never restart a chunk at receipt."""
        i = self.index(now)
        if i is None:
            return guard._step(q, v, None, now, state_time, self.observed, "expired")
        return guard.step(
            q, v, self.targets[i], now=now, state_time=state_time, action_time=self.observed
        )


@dataclass(frozen=True, slots=True)
class Preview:
    """Closed-loop rollout from a common measured state with ideal tracking."""

    index: int
    steps: int
    prefix: int
    interventions: int
    blocked: bool
    minimum_bound: float | None
    first_issue: str
    final: Values


def preview(
    model: Model,
    q: Vector,
    v: Vector,
    candidates: Sequence[Chunk],
    *,
    now: float,
    dt: float = 0.01,
    max_steps: int = 1000,
    **guard_options,
) -> list[Preview]:
    """Evaluate intact alternatives off the servo thread. Compare equal time horizons.

    The returned list is ordered by feasibility, longest uninterrupted tracking
    prefix, fewest interventions, then input order. Recheck each live tick.
    """
    if not candidates or max_steps <= 0:
        raise ValueError("Supply at least one candidate and a positive step bound")
    reference = candidates[0]
    if any(
        (x.observed, x.start, x.period, len(x.targets))
        != (reference.observed, reference.start, reference.period, len(reference.targets))
        for x in candidates
    ):
        raise ValueError("Candidate chunks must share timing and length")
    if reference.index(now) is None:
        raise ValueError("No target at requested time")
    reports = []
    for index, chunk in enumerate(candidates):
        guard = Guard(model, dt=dt, **guard_options)
        position, velocity = tuple(q), tuple(v)
        first_issue = "ok"
        steps = prefix = interventions = 0
        minimum = math.inf
        blocked = False
        for tick in range(max_steps):
            t = now + tick * dt
            if chunk.index(t) is None:
                break
            output = chunk.tick(guard, position, velocity, now=t, state_time=t)
            steps += 1
            if output.mode != "track":
                if first_issue == "ok":
                    first_issue = output.cause.issue
                interventions += 1
            elif not interventions:
                prefix += 1
            if not output.valid or output.latched:
                blocked = True
                break
            minimum = min(minimum, output.path.gap)
            position, velocity = output.q, output.v
        if steps == max_steps and not blocked and chunk.index(now + steps * dt) is not None:
            raise ValueError("Chunk exceeds max_steps")
        reports.append(
            Preview(
                index,
                steps,
                prefix,
                interventions,
                blocked,
                minimum if math.isfinite(minimum) else None,
                first_issue,
                position,
            )
        )
    return sorted(reports, key=lambda x: (x.blocked, -x.prefix, x.interventions, x.index))
