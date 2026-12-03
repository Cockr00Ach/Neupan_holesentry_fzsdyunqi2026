import math
import struct
from types import SimpleNamespace as NS

import pytest

from velocity_preview import SensorFreshnessGate, VelocityGate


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


def header(stamp, frame='map'):
    sec = int(stamp)
    nanosec = round((stamp-sec)*1.e9)
    if nanosec == 1_000_000_000:
        sec, nanosec = sec+1, 0
    return NS(stamp=NS(sec=sec, nanosec=nanosec), frame_id=frame)


def odometry(stamp=100.):
    return NS(header=header(stamp), child_frame_id='base_footprint',
              pose=NS(pose=NS(position=NS(x=0., y=0., z=0.),
                              orientation=NS(x=0., y=0., z=0., w=1.))),
              twist=NS(twist=NS(linear=NS(x=0., y=0., z=0.),
                                angular=NS(x=0., y=0., z=0.))))


def cloud(stamp=100., xyz=(1., 2., 3.)):
    return NS(header=header(stamp, 'neupan_sensor'), width=1, height=1,
              point_step=12, row_step=12, is_bigendian=False,
              fields=[NS(name=name, offset=i*4, datatype=7, count=1)
                      for i, name in enumerate(('x', 'y', 'z'))],
              data=struct.pack('<fff', *xyz))


def ready_gate(timeout=.35, command_timeout=1.):
    sensors = SensorFreshnessGate(timeout)
    gate = VelocityGate(timeout=command_timeout, sensors=sensors)
    assert sensors.observe_odometry(odometry(), 10., 100.)
    assert sensors.observe_points(cloud(), 10., 100.)
    assert sensors.ready(10., 100.)
    return gate, sensors


def test_sensor_gate_requires_both_inputs_even_in_command_callback():
    sensors = SensorFreshnessGate()
    gate = VelocityGate(sensors=sensors)
    assert gate.observe(command(1.), 10., 0, 100.) == (0., 0., 0.)
    sensors.observe_odometry(odometry(), 10., 100.)
    assert gate.observe(command(1.), 10., 0, 100.) == (0., 0., 0.)
    sensors.observe_points(cloud(), 10., 100.)
    assert gate.observe(command(1.), 10., 0, 100.) == (1., 0., 0.)


@pytest.mark.parametrize('missing', ['odometry', 'points'])
def test_each_sensor_outage_stops_continuously_fresh_commands(missing):
    gate, sensors = ready_gate()
    assert gate.observe(command(1.), 10., 0, 100.) == (1., 0., 0.)
    keep_alive = sensors.observe_points if missing == 'odometry' else sensors.observe_odometry
    message = cloud if missing == 'odometry' else odometry
    for elapsed in (.2, .351, .5, .7):
        keep_alive(message(100.+elapsed), 10.+elapsed, 100.+elapsed)
        result = gate.observe(command(1.), 10.+elapsed, 0, 100.+elapsed)
        if elapsed >= .35:
            assert result == (0., 0., 0.)
            assert gate.output(10.+elapsed, 100.+elapsed) == (0., 0., 0.)
            assert gate.last_time is None
        else:
            assert result == (1., 0., 0.)


def test_recent_receipt_does_not_hide_an_expired_source_stamp():
    sensors = SensorFreshnessGate()
    gate = VelocityGate(timeout=1., sensors=sensors)
    sensors.observe_odometry(odometry(99.7), 10., 100.)
    sensors.observe_points(cloud(99.7), 10., 100.)
    assert gate.observe(command(1.), 10., 0, 100.) == (1., 0., 0.)
    assert gate.output(10.06, 100.06) == (0., 0., 0.)
    assert 'stale_source' in gate.reason


def test_paused_ros_clock_still_expires_sensor_receipt_time():
    gate, _ = ready_gate()
    gate.observe(command(1.), 10., 0, 100.)
    assert gate.observe(command(1.), 10.351, 0, 100.) == (0., 0., 0.)
    assert 'stale_odometry' in gate.reason


@pytest.mark.parametrize('stamp', [0., 99., 99.99, 100., 100.02])
def test_zero_old_backward_duplicate_and_future_stamps_do_not_refresh(stamp):
    gate, sensors = ready_gate()
    gate.observe(command(1.), 10., 0, 100.)
    assert not sensors.observe_odometry(odometry(stamp), 10.01, 100.01)
    assert sensors.received['odometry'] is None
    assert sensors.stamps['odometry'] == 100.
    assert gate.observe(command(1.), 10.01, 0, 100.01) == (0., 0., 0.)


@pytest.mark.parametrize('invalid', ['position', 'quaternion', 'zero_quaternion',
                                    'unnormalized_quaternion', 'twist', 'frame', 'child'])
def test_invalid_odometry_cannot_keep_motion_enabled(invalid):
    gate, sensors = ready_gate()
    gate.observe(command(1.), 10., 0, 100.)
    message = odometry(100.01)
    if invalid == 'position': message.pose.pose.position.x = math.nan
    elif invalid == 'quaternion': message.pose.pose.orientation.x = math.inf
    elif invalid == 'zero_quaternion': message.pose.pose.orientation.w = 0.
    elif invalid == 'unnormalized_quaternion': message.pose.pose.orientation.w = 2.
    elif invalid == 'twist': message.twist.twist.angular.z = math.nan
    elif invalid == 'frame': message.header.frame_id = ''
    elif invalid == 'child': message.child_frame_id = ''
    assert not sensors.observe_odometry(message, 10.01, 100.01)
    assert gate.observe(command(1.), 10.01, 0, 100.01) == (0., 0., 0.)


@pytest.mark.parametrize('invalid', ['nan', 'empty', 'field', 'offset', 'count',
                                    'datatype', 'width', 'row_step', 'frame'])
def test_invalid_cloud_does_not_refresh_watchdog(invalid):
    gate, sensors = ready_gate()
    gate.observe(command(1.), 10., 0, 100.)
    message = cloud(100.01)
    if invalid == 'nan': message.data = struct.pack('<fff', math.nan, math.nan, math.nan)
    elif invalid == 'empty': message.data = b''
    elif invalid == 'field': message.fields.pop()
    elif invalid == 'offset': message.fields[0].offset = 12
    elif invalid == 'count': message.fields[0].count = 0
    elif invalid == 'datatype': message.fields[0].datatype = 1
    elif invalid == 'width': message.width = 0
    elif invalid == 'row_step': message.row_step = 11
    elif invalid == 'frame': message.header.frame_id = ''
    assert not sensors.observe_points(message, 10.01, 100.01)
    assert sensors.received['points'] is None
    assert gate.observe(command(1.), 10.01, 0, 100.01) == (0., 0., 0.)


def test_organized_big_endian_cloud_with_padding_and_nan_holes_is_measured_data():
    sensors = SensorFreshnessGate()
    message = cloud()
    message.height, message.row_step, message.is_bigendian = 2, 16, True
    message.data = (struct.pack('>fff', math.nan, math.nan, math.nan) + b'pad!'
                    + struct.pack('>fff', 1., 2., 3.) + b'pad!')
    assert sensors.observe_points(message, 10., 100.)
    assert sensors.received['points'] == 10.


def test_recovery_between_timer_ticks_cannot_replay_pre_outage_command():
    gate, sensors = ready_gate(command_timeout=2.)
    gate.observe(command(1.), 10., 0, 100.)
    # No output timer was called while inputs were absent. Observing recovery
    # must still invalidate the pre-outage command generation.
    sensors.observe_odometry(odometry(100.5), 10.5, 100.5)
    sensors.observe_points(cloud(100.5), 10.5, 100.5)
    assert sensors.ready(10.5, 100.5)
    assert gate.output(10.501, 100.501) == (0., 0., 0.)
    assert gate.reason == 'sensor_recovery_requires_command'
    assert gate.observe(command(.4), 10.502, 0, 100.502) == (.4, 0., 0.)


def test_commands_received_during_outage_are_not_replayed_after_recovery():
    gate, sensors = ready_gate()
    gate.observe(command(1.), 10., 0, 100.)
    assert gate.observe(command(2.), 10.4, 0, 100.4) == (0., 0., 0.)
    sensors.observe_odometry(odometry(100.41), 10.41, 100.41)
    sensors.observe_points(cloud(100.41), 10.41, 100.41)
    assert gate.output(10.42, 100.42) == (0., 0., 0.)
    assert gate.observe(command(.3), 10.43, 0, 100.43) == (.3, 0., 0.)


@pytest.mark.parametrize('clock', ['wall', 'ros'])
def test_clock_reset_clears_both_sensor_epochs_and_requires_new_command(clock):
    gate, sensors = ready_gate()
    gate.observe(command(1.), 10., 0, 100.)
    wall, ros = (2., 100.01) if clock == 'wall' else (10.01, 50.)
    assert gate.output(wall, ros) == (0., 0., 0.)
    assert sensors.stamps == dict(odometry=None, points=None)
    wall, ros = wall+.01, ros+.01
    sensors.observe_odometry(odometry(ros), wall, ros)
    sensors.observe_points(cloud(ros), wall, ros)
    assert gate.output(wall+.001, ros+.001) == (0., 0., 0.)
    assert gate.observe(command(.5), wall+.002, 0, ros+.002) == (.5, 0., 0.)


@pytest.mark.parametrize('clock', [math.nan, math.inf, None])
def test_invalid_ros_clock_clears_sensor_receipts_and_cached_command(clock):
    gate, sensors = ready_gate()
    gate.observe(command(1.), 10., 0, 100.)
    assert gate.output(10.01, clock) == (0., 0., 0.)
    assert sensors.received == dict(odometry=None, points=None)
