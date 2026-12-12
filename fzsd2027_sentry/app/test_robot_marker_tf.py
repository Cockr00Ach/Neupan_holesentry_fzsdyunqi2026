"""Body geometry must follow measured TF rather than cached planner poses."""
from types import SimpleNamespace as NS
from unittest.mock import Mock
import numpy as np
from scipy.spatial.transform import Rotation
from builtin_interfaces.msg import Time
from neupan_ros2_bridge import NeuPANBridge


def test_tf_locked_box_retains_height_and_full_body_rotation_without_pose_updates():
    node=NS(robot_state=np.zeros((3,1)),robot_marker_follow_tf=True,
        map_frame='map',base_frame='gimbal_navigation_base',
        box_length=.6,box_width=.6,box_height=.5,z_robot=.25,
        get_clock=lambda:NS(now=lambda:NS(to_msg=lambda:Time(sec=100))),
        get_parameter=lambda _:NS(value=0.),robot_marker_pub=Mock())
    NeuPANBridge._publish_robot_marker(node)
    m=node.robot_marker_pub.publish.call_args.args[0]
    assert m.header.frame_id=='gimbal_navigation_base' and m.frame_locked
    assert m.header.stamp.sec==m.header.stamp.nanosec==0
    local=np.array([m.pose.position.x,m.pose.position.y,m.pose.position.z])
    np.testing.assert_allclose(local,[0,0,.25])
    # RViz's live TF composition preserves tilt and measured translation. No
    # new MPC pose/marker is needed as the physical body's transform changes.
    for xyz,rpy in [([1,2,.05],[.1,-.2,.7]),([2,3,.08],[-.2,.3,1.2])]:
        r=Rotation.from_euler('xyz',rpy)
        world=r.apply(local)+xyz
        expected=r.apply([0,0,.25])+xyz
        np.testing.assert_allclose(world,expected)
        q=m.pose.orientation
        np.testing.assert_allclose([q.x,q.y,q.z,q.w],[0,0,0,1])
    node.robot_marker_pub.publish.assert_called_once()
