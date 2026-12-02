import argparse,json,math,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy,HistoryPolicy
from sensor_msgs.msg import PointCloud2
from nav_msgs.msg import Odometry
from std_msgs.msg import String

def robust(msg):
 dtype=np.dtype({'names':['x','y','z'],'formats':[('>' if msg.is_bigendian else '<')+'f4']*3,'offsets':[{f.name:f.offset for f in msg.fields}[k] for k in ['x','y','z']],'itemsize':msg.point_step})
 v=np.ndarray((msg.height,msg.width),dtype=dtype,buffer=bytes(msg.data),strides=(msg.row_step,msg.point_step))
 a=np.column_stack([v[k].ravel() for k in ['x','y','z']]);return a[np.isfinite(a).all(axis=1)]

class Probe(Node):
 def __init__(self):
  super().__init__('neupan_readonly_lidar_probe');self.pose=None;self.rows=[];self.samples={};self.frames={};self.sensor_height=.45
  q=QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,history=HistoryPolicy.KEEP_LAST,depth=4)
  self.create_subscription(PointCloud2,'/red_standard_robot1/livox/lidar',lambda m:self.cloud(m,'raw'),q)
  self.create_subscription(PointCloud2,'/neupan_obstacles',lambda m:self.cloud(m,'filtered'),q)
  self.create_subscription(Odometry,'/red_standard_robot1/chassis_odometry_gt',self.odom,10)
  self.create_subscription(String,'/neupan_status',self.status,10)
 def status(self,m):
  self.sensor_height=float(json.loads(m.data).get('lidar_height',self.sensor_height))
 def odom(self,m):
  p,q=m.pose.pose.position,m.pose.pose.orientation
  y=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));self.pose=(p.x,p.y,y)
 def cloud(self,m,key):
  a=robust(m);self.samples[key]=a;self.frames[key]=self.frames.get(key,0)+1
  if self.frames[key]>1 and self.frames[key]%10:return
  w=a.copy()
  if key=='raw' and self.pose:
   x,y,yaw=self.pose;c,s=math.cos(yaw),math.sin(yaw);w[:,0]=c*a[:,0]-s*a[:,1]+x;w[:,1]=s*a[:,0]+c*a[:,1]+y;w[:,2]=a[:,2]+self.sensor_height
  wall=(abs(w[:,0])<.35)&(abs(w[:,1])<.75)&(w[:,2]>.06)&(w[:,2]<.85)
  forward=(a[:,0]>0)&(abs(a[:,1])<.8)&(a[:,2]>-.39)&(a[:,2]<.4)
  nearest=a[forward][:20].round(4).tolist()
  z=np.percentile(a[:,2],[0,.5,5,25,50,75,95,99,100]).round(4).tolist() if len(a) else []
  row={'topic':key,'frame':self.frames[key],'pose':self.pose,'sensor_height':self.sensor_height,'meta':{'width':m.width,'height':m.height,'point_step':m.point_step,'row_step':m.row_step,'bytes':len(m.data),'is_bigendian':m.is_bigendian,'frame_id':m.header.frame_id,'fields':[[f.name,f.offset,f.datatype,f.count] for f in m.fields]},'finite':len(a),'xyz_min':a.min(0).round(4).tolist() if len(a) else [],'xyz_max':a.max(0).round(4).tolist() if len(a) else [],'z_percentiles':z,'world_wall_hits':int(wall.sum()),'wall_points':w[wall][:30].round(4).tolist(),'forward_count':int(forward.sum()),'forward_samples':nearest}
  self.rows.append(row);print(json.dumps(row),flush=True)

p=argparse.ArgumentParser();p.add_argument('--seconds',type=float,default=6);p.add_argument('--out',default='/tmp/neupan_lidar_probe');args=p.parse_args()
rclpy.init();n=Probe();end=time.monotonic()+args.seconds
while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.1)
Path(args.out+'.json').write_text(json.dumps(n.rows,indent=2)+'\n');np.savez_compressed(args.out+'.npz',**n.samples,pose=n.pose)
print('frames',n.frames,'output',args.out,flush=True);n.destroy_node();rclpy.shutdown()
