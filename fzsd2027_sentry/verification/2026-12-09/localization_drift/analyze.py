"""Read-only analysis of the two latest recorded SQLite bags; never publishes ROS."""
import os
os.environ.setdefault('MPLCONFIGDIR', '/tmp/drift-mpl')
import json, sqlite3, pathlib, struct
import numpy as np
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation

OUT = pathlib.Path(__file__).resolve().parent
ROOT = OUT.parents[2]

def stamp(h):
    return h.stamp.sec + h.stamp.nanosec*1e-9

def vec(v): return [v.x,v.y,v.z]

def custom(data):
    # CDR alignment is relative to the payload, following the 4-byte encapsulation.
    b=memoryview(data)[4:]; sec,ns,n=struct.unpack_from('<iII', b,0)
    p=(12+n+7)//8*8
    tb,num=struct.unpack_from('<QI',b,p); p+=16
    count=struct.unpack_from('<I',b,p)[0]; p+=4
    dtype=np.dtype({'names':['offset','x','y','z','reflect','tag','line'],
                   'formats':['<u4','<f4','<f4','<f4','u1','u1','u1'],
                   'offsets':[0,4,8,12,16,17,18],'itemsize':20})
    # The final sequence element has no alignment padding at message end.
    payload=bytes(b[p:])
    assert count*20-1 <= len(payload) <= count*20, (len(payload),count)
    payload=payload.ljust(count*20,b'\x00')
    a=np.ndarray((count,),dtype=dtype,buffer=payload,strides=(20,))
    xyz=np.column_stack([a[k] for k in ['x','y','z']]); r=np.linalg.norm(xyz,axis=1)
    return dict(s=sec+ns*1e-9,timebase=tb*1e-9,n=num,count=count,
                offset_min=float(a['offset'].min()*1e-9),offset_max=float(a['offset'].max()*1e-9),
                offset_back=int(np.sum(np.diff(a['offset'].astype('i8'))<0)),
                near=float(np.mean(r<.75)),far=float(np.mean(r>3)),
                range50=float(np.median(r)),tag_bad=float(np.mean((a['tag']&0x30)!=0)))

for d in sorted((ROOT/'recordings').glob('robot_*'))[-2:]:
    con=sqlite3.connect(f'file:{d}/bag/bag_0.db3?mode=ro',uri=True)
    topics={i:(n,t) for i,n,t in con.execute('select id,name,type from topics')}
    t0=con.execute('select min(timestamp) from messages').fetchone()[0]*1e-9
    rows={}; types={}
    for tid,ts,blob in con.execute('select topic_id,timestamp,data from messages order by timestamp,id'):
        name,typ=topics[tid]
        if name.startswith('/neupan_') and name!='/neupan_status': continue
        if typ in ['nav_msgs/msg/Path','nav_msgs/msg/OccupancyGrid']: continue
        r={'t':ts*1e-9-t0}
        if typ=='livox_ros_driver2/msg/CustomMsg':
            r.update(custom(blob))
        elif typ=='rmoss_interfaces/msg/ChassisCmd': continue
        else:
            if typ not in types: types[typ]=get_message(typ)
            m=deserialize_message(blob,types[typ])
            if hasattr(m,'header'): r.update(s=stamp(m.header),frame=m.header.frame_id)
            if typ=='nav_msgs/msg/Odometry':
                q=m.pose.pose.orientation
                r.update(p=vec(m.pose.pose.position),q=[q.x,q.y,q.z,q.w],v=vec(m.twist.twist.linear),w=vec(m.twist.twist.angular),child=m.child_frame_id)
            elif typ=='sensor_msgs/msg/Imu': r.update(a=vec(m.linear_acceleration),w=vec(m.angular_velocity))
            elif typ=='sensor_msgs/msg/PointCloud2': r.update(n=m.width*m.height)
            elif typ=='std_msgs/msg/String':
                try:r['value']=json.loads(m.data)
                except ValueError:r['value']=m.data
            elif typ=='rcl_interfaces/msg/Log': r.update(level=m.level,node=m.name,msg=m.msg)
            elif typ=='geometry_msgs/msg/Twist': r.update(v=vec(m.linear),w=vec(m.angular))
            elif typ=='tf2_msgs/msg/TFMessage':
                for tf in m.transforms:
                    key=name+':'+tf.header.frame_id+'->'+tf.child_frame_id
                    q=tf.transform.rotation
                    rows.setdefault(key,[]).append(dict(t=r['t'],s=stamp(tf.header),p=vec(tf.transform.translation),q=[q.x,q.y,q.z,q.w]))
                continue
        rows.setdefault(name,[]).append(r)
    (OUT/(d.name+'.json')).write_text(json.dumps({'t0':t0,'rows':rows}))
    print(d.name, 'start',t0)
    for name,rs in rows.items():
        if not rs:continue
        ss=np.array([r['s'] for r in rs if 's'in r]); ds=np.diff(ss)
        print(name,len(rs),'time',round(rs[0]['t'],3),round(rs[-1]['t'],3),
              'stamp dt min/max',np.round([ds.min(),ds.max()],6) if len(ds) else '', 'back',int(sum(ds<0)))
        if 'p'in rs[0]:
            p=np.array([r['p'] for r in rs]);print('  position first/last',np.round(p[[0,-1]],3).tolist())
        if name=='/rosout':
            for r in rs:
                if r['node']!='rosbag2_recorder': print(' LOG',round(r['t'],3),r['node'],r['msg'])
