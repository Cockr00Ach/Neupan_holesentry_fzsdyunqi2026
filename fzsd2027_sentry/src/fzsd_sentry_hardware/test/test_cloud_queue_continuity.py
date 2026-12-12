"""Queue delay must not look like a sensor outage; actual missing time still latches."""
from collections import deque
from types import SimpleNamespace as NS
from unittest.mock import Mock
from fzsd_sentry_hardware.sensor_adapter import SensorAdapter
from fzsd_sentry_hardware.stream_check import StreamContinuity


def node():
    n=NS(counts={'raw_clouds':0,'rejected_clouds':0},p={'lidar_frame':'front_mid360'},
         now=1.,stream=StreamContinuity(.25),pending_clouds=deque(maxlen=10),
         last_input_wall={},last_input_stamp={},drain_clouds=Mock(),latch_stream_fault=Mock())
    n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(n.now*1e9)))
    n.valid_stamp=lambda t:0<=n.now-t<.05
    return n


def cloud(stamp):
    return NS(header=NS(frame_id='front_mid360',stamp=NS(sec=int(stamp),nanosec=round((stamp-int(stamp))*1e9))))


def test_stale_queued_frames_count_for_continuity_without_renewing_sensor_freshness():
    n=node();SensorAdapter.pointcloud(n,cloud(1.));n.now=1.5
    for i in range(1,23):SensorAdapter.pointcloud(n,cloud(1.+i*.02))
    assert n.last_input_stamp['points']==1.
    SensorAdapter.pointcloud(n,cloud(1.5))
    assert n.stream.fault is None
    assert n.last_input_stamp['points']==1.5
    n.latch_stream_fault.assert_not_called()


def test_actual_source_gap_still_requires_restart():
    n=node();SensorAdapter.pointcloud(n,cloud(1.));n.now=1.5
    SensorAdapter.pointcloud(n,cloud(1.5))
    assert n.stream.fault=='lidar_source_gap'
    n.latch_stream_fault.assert_called_once()
    assert n.last_input_stamp['points']==1.


def test_delayed_imu_samples_prove_continuity_without_updating_inertial_state():
    n=node();n.inertial=NS(add=Mock())
    def imu(t):
        m=cloud(t);m.angular_velocity=NS(x=0.,y=0.,z=0.)
        return m
    SensorAdapter.raw_imu(n,imu(1.));n.inertial.add.reset_mock();n.now=1.5
    for i in range(1,45):SensorAdapter.raw_imu(n,imu(1.+i*.01))
    n.inertial.add.assert_not_called()
    SensorAdapter.raw_imu(n,imu(1.5))
    assert n.stream.fault is None
    n.inertial.add.assert_called_once()
    n.latch_stream_fault.assert_not_called()


def test_actual_imu_source_gap_still_latches():
    n=node();n.inertial=NS(add=Mock())
    m=cloud(1.);m.angular_velocity=NS(x=0.,y=0.,z=0.)
    SensorAdapter.raw_imu(n,m);n.now=1.5
    m=cloud(1.5);m.angular_velocity=NS(x=0.,y=0.,z=0.)
    SensorAdapter.raw_imu(n,m)
    assert n.stream.fault=='imu_source_gap'
    n.latch_stream_fault.assert_called_once()
