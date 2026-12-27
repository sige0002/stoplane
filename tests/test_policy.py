import math

import pytest
from stoplane import Chunk, Guard, openarm, preview
from stoplane.demo import scenarios


def test_inference_time_counts_against_watchdog(rail):
    chunk = Chunk(([0.1], [0.2], [-0.1]), observed=0.0, period=0.05)
    assert chunk.index(0.125) == 2
    g = Guard(rail(), action_timeout=0.2)
    step = chunk.tick(g, [0], [0], now=0.125, state_time=0.125)
    assert step.v[0] < 0
    g = Guard(rail(), action_timeout=0.1)
    step = chunk.tick(g, [0], [0], now=0.125, state_time=0.125)
    assert step.latched and step.cause.issue == "stale_target"


def test_future_scheduled_chunk_cannot_bypass_action_expiry(rail):
    g = Guard(rail(), action_timeout=0.15)
    chunk = Chunk(([0.1],), observed=0.0, period=0.05, start=0.3)
    assert chunk.index(0.2) is None
    step = chunk.tick(g, [0], [0], now=0.305, state_time=0.305)
    assert step.mode == "brake" and step.cause.issue == "stale_target"


def test_exhaustion_latches_even_if_packet_is_still_fresh(rail):
    g = Guard(rail())
    c = Chunk(([0.1],), observed=0.1, period=0.025)
    step = c.tick(g, [0], [0], now=0.125, state_time=0.125)
    assert step.mode == "brake" and step.cause.issue == "expired"
    c = Chunk(([0.2],), observed=0.135, period=0.025)
    assert c.tick(g, [0], [0], now=0.135, state_time=0.135).latched


def test_chunk_uses_immutable_rows_and_exact_time_boundaries():
    rows = [[1], [2], [3]]
    c = Chunk(rows, observed=1_000_000.0, period=0.02)
    rows[1][0] = 0
    assert c.targets[1][0] == 2
    for i in range(3):
        t = c.start + c.period * i
        assert c.index(t) == i
        assert c.index(math.nextafter(t, -math.inf)) == (i - 1 if i else None)


@pytest.mark.parametrize(
    "args",
    [
        ((), 1, 0.1),
        (((1,), (1, 2)), 1, 0.1),
        (((1,),), 1, 0),
        (((1,),), math.inf, 0.1),
        (((1,),), 1, 0.1, 0),
        (((True,),), 1, 0.1),
        ((("1",),), 1, 0.1),
        (((1,),), True, 0.1),
        (((1,),), 1e20, 0.01),
    ],
)
def test_reject_malformed_chunks(args):
    with pytest.raises(ValueError):
        Chunk(*args)


def test_candidate_selection_preserves_whole_chunk():
    m = openarm()
    options = scenarios()
    candidates = [Chunk((options[key].target,) * 10, 0, 0.05) for key in ("cross", "clear")]
    best, other = preview(m, m.home, [0] * 14, candidates, now=0.1, action_timeout=0.5)
    assert best.index == 1 and best.prefix == best.steps == 40
    assert other.interventions > 0 and not other.blocked and other.minimum_bound > 0.01


def test_reject_mismatched_or_truncated_previews(rail):
    args = rail(), [0], [0]
    a, b = Chunk(([1],), 0, 0.1), Chunk(([0],), 0, 0.2)
    with pytest.raises(ValueError):
        preview(*args, [a, b], now=0.02)
    with pytest.raises(ValueError):
        preview(*args, [a], now=0.3)
    with pytest.raises(ValueError):
        preview(*args, [a], now=0, max_steps=1)


def test_invalid_hypothesis_is_blocked(rail):
    opts = [Chunk(([float("nan")],), 0, 0.1), Chunk(([0.1],), 0, 0.1)]
    best, bad = preview(rail(), [0], [0], opts, now=0)
    assert best.index == 1 and not best.blocked
    assert bad.blocked and bad.first_issue == "invalid_target"
