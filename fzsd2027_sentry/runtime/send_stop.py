#!/usr/bin/env python3
"""Cancel this controller and briefly publish zero while its transport is alive."""
import argparse
import time
import rclpy
from geometry_msgs.msg import Twist
from rmoss_interfaces.msg import ChassisCmd
from std_msgs.msg import Empty

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--cancel-topic',default='/neupan_cancel')
parser.add_argument('--chassis-topic',default='/red_standard_robot1/robot_base/chassis_cmd')
parser.add_argument('--twist-topic')
args=parser.parse_args()
rclpy.init()
node=rclpy.create_node('fzsd2027_sentry_shutdown')
cancel=node.create_publisher(Empty,args.cancel_topic,10)
chassis=node.create_publisher(ChassisCmd,args.chassis_topic,10)
twist=node.create_publisher(Twist,args.twist_topic,10) if args.twist_topic else None
message=ChassisCmd();message.type=ChassisCmd.VELOCITY
end=time.monotonic()+.8
while time.monotonic()<end:
    cancel.publish(Empty());chassis.publish(message)
    if twist:twist.publish(Twist())
    rclpy.spin_once(node,timeout_sec=.04)
node.destroy_node();rclpy.shutdown()

