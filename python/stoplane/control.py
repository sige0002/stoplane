"""Servo filter and relative-degree-two barrier API."""

from __future__ import annotations

from collections.abc import Mapping, Set
from dataclasses import dataclass
from numbers import Real
from typing import Literal

from . import _core
from .model import Check, Model, Vector

Values = tuple[float, ...]


@dataclass(frozen=True, slots=True)
class Dynamics:
    """Instantaneous actuator model, lower <= mass @ ddq + bias <= upper."""

    mass: list[Vector]
    bias: Vector
    lower: Vector
    upper: Vector


@dataclass(frozen=True, slots=True)
class Projection:
    status: str
    cause: Check
    acceleration: Values | None
    torque: Values | None
    iterations: int
    rows: int
    residual: float

    @property
    def feasible(self) -> bool:
        return self.acceleration is not None


class Barrier:
    """Minimum-change acceleration QP. Use one instance per servo stream.

    The result is local to the supplied state. See Guard for the additional
    swept-volume and backup-stop checks on joint targets.
    """

    def __init__(
        self, model: Model, *, dt=0.01, margin=0.01, omega=12.0, activation=0.12, iterations=80
    ):
        self.model = model
        self._barrier = _core.Barrier(model._native, dt, margin, omega, activation, iterations)

    def project(
        self, q: Vector, v: Vector, acceleration: Vector, *, dynamics: Dynamics | None = None
    ) -> Projection:
        dyn = None
        if dynamics is not None:
            dyn = (dynamics.mass, dynamics.bias, dynamics.lower, dynamics.upper)
        status, cause, *fields = self._barrier.project(q, v, acceleration, dyn)
        return Projection(status, Check(*cause), *fields)


@dataclass(frozen=True, slots=True)
class Command:
    mode: Literal["track", "filter", "limit", "brake", "fault"]
    cause: Check
    path: Check | None
    q: Values | None
    v: Values | None
    acceleration: Values | None
    stop: Values | None
    acceleration_time: float
    stop_time: float
    fraction: float
    evaluations: int
    latched: bool

    @property
    def valid(self) -> bool:
        return self.mode != "fault"


def _number(x):
    if type(x) in (int, float) or (isinstance(x, Real) and not isinstance(x, bool)):
        return float(x)
    raise TypeError("Expected a real number")


def _vector(data):
    # The native guard turns malformed states into faults and malformed
    # commands into latched brake requests. Never drop the failing tick.
    if isinstance(data, (str, bytes, bytearray, Mapping, Set)):
        return ()
    try:
        return tuple(map(_number, data))
    except (TypeError, ValueError, OverflowError):
        return ()


def _time(t):
    try:
        return _number(t)
    except (TypeError, ValueError, OverflowError):
        return float("nan")


class Guard:
    """Stateful joint-target governor. All timestamps share a monotonic clock."""

    def __init__(
        self,
        model: Model,
        *,
        dt=0.01,
        margin=0.01,
        coast=0.02,
        gain=8.0,
        action_timeout=0.15,
        state_timeout=0.02,
        tracking_limit=0.05,
        budget=127,
        omega=12.0,
        activation=0.12,
        iterations=80,
    ):
        self.model = model
        self.dt = dt
        self._guard = _core.Guard(
            model._native,
            dt,
            margin,
            coast,
            gain,
            action_timeout,
            state_timeout,
            tracking_limit,
            budget,
            omega,
            activation,
            iterations,
        )

    @property
    def latched(self) -> bool:
        return self._guard.latched

    def reset(self, q: Vector, v: Vector, *, now: float, state_time: float) -> bool:
        """Allow new observations only after a fresh, stationary, clear measurement."""
        return self._guard.reset(_vector(q), _vector(v), _time(now), _time(state_time))

    def step(
        self,
        q: Vector,
        v: Vector,
        target: Vector | None,
        *,
        now: float,
        state_time: float,
        action_time: float,
    ) -> Command:
        """Check the next reference. Use target=None to request a latched stop."""
        return self._step(
            q, v, target, now, state_time, action_time, "requested" if target is None else ""
        )

    def _step(self, q, v, target, now, state_time, action_time, request):
        mode, cause, path, *fields = self._guard.step(
            _vector(q),
            _vector(v),
            _vector(target),
            _time(now),
            _time(state_time),
            _time(action_time),
            request,
        )
        return Command(mode, Check(*cause), None if mode == "fault" else Check(*path), *fields)
