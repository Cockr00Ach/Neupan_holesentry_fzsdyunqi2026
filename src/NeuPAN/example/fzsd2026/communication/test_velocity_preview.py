import math
from types import SimpleNamespace as NS

from velocity_preview import VelocityGate


def command(x=0., y=0., w=0., kind=0):
    return NS(type=kind, twist=NS(linear=NS(x=x, y=y, z=0.), angular=NS(x=0., y=0., z=w)))


def test_conversion_preserves_signed_chassis_velocity():
    gate = VelocityGate()
    assert gate.observe(command(-1., 2., -.4), 10., 0) == (-1., 2., -.4)
    assert gate.output(10.249) == (-1., 2., -.4)
    assert gate.output(10.25) == (0., 0., 0.)
    assert gate.reason == 'timeout'


def test_invalid_follow_and_unknown_types_clear_cached_motion():
    gate = VelocityGate()
    for kind in (1, 2, 255):
        gate.observe(command(1.), 10., 0)
        assert gate.observe(command(1., kind=kind), 10.01, 0) == (0., 0., 0.)
        assert gate.output(10.02) == (0., 0., 0.)
        assert gate.reason == 'unsupported_type'


def test_nonfinite_nonplanar_and_limits_fail_closed_then_recover():
    gate = VelocityGate()
    for value in (math.nan, math.inf, -math.inf):
        assert gate.observe(command(value), 1., 0) == (0., 0., 0.)
        assert gate.reason == 'nonfinite'
    invalid = command(1.)
    invalid.twist.angular.x = .01
    assert gate.observe(invalid, 1., 0) == (0., 0., 0.)
    assert gate.reason == 'nonplanar'
    assert gate.observe(command(4., 4.), 1., 0) == (0., 0., 0.)
    assert gate.reason == 'over_limit'
    assert gate.observe(command(.3, .2, -.1), 2., 0) == (.3, .2, -.1)
    assert gate.accepted == 1 and gate.rejected == 5


def test_missing_input_and_clock_reversal_never_replay():
    gate = VelocityGate()
    assert gate.output(3.) == (0., 0., 0.)
    gate.observe(command(1.), 5., 0)
    assert gate.output(4.) == (0., 0., 0.)
    assert gate.output(5.01) == (0., 0., 0.)
