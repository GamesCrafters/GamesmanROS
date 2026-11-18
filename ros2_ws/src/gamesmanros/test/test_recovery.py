#!/usr/bin/env python3
"""
Failure recovery: a failed move returns the arm home and is retried
`move_retries` more times (default 2), then reports failure so the game stops.
No other move is ever substituted.

Pure logic, no arm and no running ROS graph: the sequencer's two motion calls
are replaced by a scripted fake.

    cd src/gamesmanros && python3 -m pytest test/test_recovery.py -v
"""

import asyncio
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

pytest.importorskip('rclpy')
pytest.importorskip('gamesmanros_interfaces')

from gamesmanros.robot_control import MotionSequencer   # noqa: E402
from gamesmanros.coords import CoordConverter           # noqa: E402


class FakeSeq(MotionSequencer):
    """Records every command; `fail` is a set of 1-based call numbers to fail."""

    def __init__(self, fail=(), always_fail_arm_at=None, **kw):
        super().__init__(None, None, **kw)
        self.calls = []
        self.fail = set(fail)
        self.always_fail_arm_at = always_fail_arm_at   # (x, y, z) that never works

    async def _send_arm(self, x, y, z):
        self.calls.append(('arm', round(x, 6), round(y, 6), round(z, 6)))
        if self.always_fail_arm_at is not None and \
                (round(x, 6), round(y, 6), round(z, 6)) == self.always_fail_arm_at:
            return False
        return len(self.calls) not in self.fail

    async def _send_gripper(self, open_):
        self.calls.append(('grip', open_))
        return len(self.calls) not in self.fail


CONV = CoordConverter()
HOME = tuple(round(v, 6) for v in CONV.home())
BEFORE, AFTER = [0.25, 0.25], [0.75, 0.75]   # normalized board (u, v)


def run(seq):
    return asyncio.run(seq.pick_and_place(CONV, BEFORE, AFTER))


def homes(seq):
    return [c for c in seq.calls if c == ('arm',) + HOME]


def test_home_is_board_centre_at_travel_height():
    x, y, z = CONV.home()
    assert z == pytest.approx(CONV.lift_z)
    cx, cy, _ = CONV.to_meters([0.5, 0.5], 0)
    assert (x, y) == pytest.approx((cx, cy))


def test_clean_move_never_goes_home():
    seq = FakeSeq()
    assert run(seq) is True
    assert len(seq.calls) == 9
    assert homes(seq) == []


def test_one_failure_goes_home_then_succeeds():
    seq = FakeSeq(fail={3})                      # descend onto piece, 1st attempt
    assert run(seq) is True
    assert len(homes(seq)) == 1
    assert seq.calls[3] == ('arm',) + HOME       # home immediately after failure


def test_permanent_failure_makes_three_attempts_and_goes_home_each_time():
    bad = tuple(round(v, 6) for v in CONV.to_meters(AFTER, CONV.pickup_z * 1000.0))
    seq = FakeSeq(always_fail_arm_at=bad)        # target cell unreachable
    assert run(seq) is False
    assert len(homes(seq)) == 3                  # after EVERY failure, incl. last
    assert seq.calls[-1] == ('arm',) + HOME


def test_move_retries_is_configurable():
    bad = tuple(round(v, 6) for v in CONV.to_meters(AFTER, CONV.pickup_z * 1000.0))
    seq = FakeSeq(always_fail_arm_at=bad, move_retries=0)
    assert run(seq) is False
    assert len(homes(seq)) == 1


def test_retry_after_grip_does_not_reopen_gripper():
    """Failing while holding the piece must not drop it at the home pose."""
    bad = tuple(round(v, 6) for v in CONV.to_meters(AFTER, CONV.pickup_z * 1000.0))
    seq = FakeSeq(always_fail_arm_at=bad)
    run(seq)
    opens_after_first_grip = [c for c in seq.calls if c == ('grip', True)]
    # one open at the very start, then none until a release attempt that is
    # only reached once the target descent succeeds (it never does here)
    assert len(opens_after_first_grip) == 1


def test_failure_before_grip_restarts_from_the_top():
    seq = FakeSeq(fail={2})                      # hover fails on attempt 1
    assert run(seq) is True
    # open (attempt 1), open again on the retry, open for the final release
    assert seq.calls.count(('grip', True)) == 3
    assert seq.calls[3] == ('grip', True)        # call right after home


def test_unreachable_home_gives_up_without_more_retries():
    seq = FakeSeq(fail={3}, always_fail_arm_at=HOME)
    assert run(seq) is False
    assert len(homes(seq)) == 1                  # tried home once, then stopped
