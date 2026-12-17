"""Heavy scan work stays bounded without fabricating a newer observation."""
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock
from threading import Lock
from sensor_msgs.msg import PointCloud2
from neupan_ros2_bridge import NeuPANBridge


def node():
    return SimpleNamespace(pointcloud_processing_rate=12.,_pending_pointcloud=deque(maxlen=12),
        robot_state=object(),pointcloud_callback=Mock(),_consume_pending_odometry=Mock(),
        _scan_pose_history=deque([(1.,0.,0.,0.,0.,0.,0.)]),
        get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=1_030_000_000)))


def frame(nanos):
    m=PointCloud2();m.header.stamp.sec=1;m.header.stamp.nanosec=nanos;return m


def test_burst_keeps_only_latest_scan_and_original_source_time():
    n=node();first,last=frame(0),frame(20_000_000)
    NeuPANBridge.receive_pointcloud(n,first);NeuPANBridge.receive_pointcloud(n,last)
    n.pointcloud_callback.assert_not_called()
    NeuPANBridge.process_pending_pointcloud(n)
    n.pointcloud_callback.assert_called_once_with(last)
    assert not n._pending_pointcloud and last.header.stamp.nanosec==20_000_000


def test_wait_for_pose_then_drop_stale_scan_without_renewing_freshness():
    n=node();n._scan_pose_history.clear();m=frame(0)
    NeuPANBridge.receive_pointcloud(n,m);NeuPANBridge.process_pending_pointcloud(n)
    assert list(n._pending_pointcloud)==[m]
    n.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=2_000_000_000))
    NeuPANBridge.process_pending_pointcloud(n)
    assert not n._pending_pointcloud
    n.pointcloud_callback.assert_not_called()


def test_legacy_immediate_mode_keeps_existing_contract():
    n=node();n.pointcloud_processing_rate=0.;m=frame(0)
    NeuPANBridge.receive_pointcloud(n,m)
    n.pointcloud_callback.assert_called_once_with(m)
    assert not n._pending_pointcloud


def test_newest_future_scan_cannot_starve_alignable_scan():
    n=node();n.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=1_120_000_000))
    older,newer=frame(20_000_000),frame(110_000_000)
    NeuPANBridge.receive_pointcloud(n,older);NeuPANBridge.receive_pointcloud(n,newer)
    NeuPANBridge.process_pending_pointcloud(n)
    n.pointcloud_callback.assert_called_once_with(older)
    assert list(n._pending_pointcloud)==[newer]
    n._scan_pose_history.append((1.1,0.,0.,0.,0.,0.,0.))
    NeuPANBridge.process_pending_pointcloud(n)
    assert n.pointcloud_callback.call_count==2
    assert not n._pending_pointcloud


def test_pending_memory_stays_bounded_under_input_burst():
    n=node()
    for i in range(100):NeuPANBridge.receive_pointcloud(n,frame(i*1_000_000))
    assert len(n._pending_pointcloud)==12
    NeuPANBridge.process_pending_pointcloud(n)
    # Newest received source stamp is too far ahead of the last pose: use
    # neither a fabricated pose nor an old discarded scan.
    n.pointcloud_callback.assert_not_called()


def test_independent_receiver_can_append_while_scan_is_processed():
    n=node();n._pointcloud_queue_lock=Lock()
    old,new=frame(0),frame(20_000_000)
    NeuPANBridge.receive_pointcloud(n,old)
    def process(msg):
        assert msg is old
        NeuPANBridge.receive_pointcloud(n,new)
    n.pointcloud_callback=Mock(side_effect=process)
    NeuPANBridge.process_pending_pointcloud(n)
    assert list(n._pending_pointcloud)==[new]


def test_processing_without_a_measured_pose_does_not_renew_cloud_freshness():
    n=node();n._cloud_stamp=.1
    n._scan_pose_history.clear()
    n.robot_state=None
    # No scan processing or timestamp renewal without a measured pose.
    NeuPANBridge.receive_pointcloud(n,frame(0))
    NeuPANBridge.process_pending_pointcloud(n)
    n.pointcloud_callback.assert_not_called()
