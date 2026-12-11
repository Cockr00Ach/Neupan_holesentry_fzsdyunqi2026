#!/usr/bin/env python3
"""Read original SQLite rosbag files without starting ROS or publishing data."""
import argparse,json,math,re,sqlite3,struct
from pathlib import Path
import numpy as np
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def vector(v):return [v.x,v.y,v.z]
def stamp(h):return h.stamp.sec+h.stamp.nanosec*1e-9
def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def percentiles(values):
 a=np.asarray(values,dtype=float);a=a[np.isfinite(a)]
 return None if not len(a) else dict(zip(['p50','p95','max'],map(float,np.percentile(a,[50,95,100]))))
def angle(a,b):return math.degrees(math.atan2(a[0]*b[1]-a[1]*b[0],float(np.dot(a,b))))
def rotate(v,y):
 c,s=math.cos(y),math.sin(y);return np.array([c*v[0]-s*v[1],s*v[0]+c*v[1]])
def nearest_before(rows,t,max_age=.3):
 if not rows:return None
 ts=np.asarray([r['t'] for r in rows]);i=int(np.searchsorted(ts,t,side='right')-1)
 return rows[i] if i>=0 and t-ts[i]<=max_age else None

def read_session(folder):
 rows={};headers={};types={};dbs=sorted((folder/'bag').glob('*.db3'));schemas={};verified=[]
 skip={'sensor_msgs/msg/PointCloud2','livox_ros_driver2/msg/CustomMsg'}
 wanted={'nav_msgs/msg/Odometry','nav_msgs/msg/Path','geometry_msgs/msg/Twist','geometry_msgs/msg/PoseStamped','sensor_msgs/msg/Imu','std_msgs/msg/String','rmoss_interfaces/msg/ChassisCmd','rcl_interfaces/msg/Log','tf2_msgs/msg/TFMessage'}
 for db in dbs:
  with sqlite3.connect(db.resolve().as_uri()+'?mode=ro',uri=True) as con:
   con.execute('PRAGMA query_only=ON')
   topics={i:(n,t) for i,n,t in con.execute('SELECT id,name,type FROM topics')};schemas.update({n:t for n,t in topics.values()})
   selected=[i for i,(name,typ) in topics.items() if typ in wanted]
   for tid,ts,blob in con.execute('SELECT topic_id,timestamp,data FROM messages WHERE topic_id IN ('+','.join('?'*len(selected))+') ORDER BY timestamp,id',selected):
    name,typ=topics[tid];t=ts*1e-9;types.setdefault(typ,None)
    if types[typ] is None:types[typ]=get_message(typ)
    m=deserialize_message(blob,types[typ]);r={'t':t}
    if hasattr(m,'header'):r.update(s=stamp(m.header),frame=m.header.frame_id)
    if typ=='nav_msgs/msg/Odometry':r.update(p=vector(m.pose.pose.position),yaw=yaw(m.pose.pose.orientation),v=vector(m.twist.twist.linear),w=vector(m.twist.twist.angular))
    elif typ=='geometry_msgs/msg/Twist':r.update(v=vector(m.linear),w=vector(m.angular))
    elif typ=='rmoss_interfaces/msg/ChassisCmd':r.update(v=vector(m.twist.linear),w=vector(m.twist.angular),mode=m.type)
    elif typ=='sensor_msgs/msg/Imu':r.update(a=vector(m.linear_acceleration),w=vector(m.angular_velocity))
    elif typ=='nav_msgs/msg/Path':r['xy']=[[p.pose.position.x,p.pose.position.y] for p in m.poses]
    elif typ=='std_msgs/msg/String':
     try:r['value']=json.loads(m.data)
     except ValueError:r['value']=m.data
    elif typ=='rcl_interfaces/msg/Log':r.update(node=m.name,msg=m.msg,s=m.stamp.sec+m.stamp.nanosec*1e-9)
    elif typ=='geometry_msgs/msg/PoseStamped':r['goal']=vector(m.pose.position)
    elif typ=='tf2_msgs/msg/TFMessage':
     for tf in m.transforms:
      if tf.header.frame_id=='map' and tf.child_frame_id=='odom':r.update(p=vector(tf.transform.translation),q=[tf.transform.rotation.x,tf.transform.rotation.y,tf.transform.rotation.z,tf.transform.rotation.w])
     if 'p' not in r:continue
    rows.setdefault(name,[]).append(r)
   for tid,(name,typ) in topics.items():
    if typ not in skip:continue
    stream=headers.setdefault(name,[])
    shard_start=len(stream)
    for ts,prefix in con.execute('SELECT timestamp,substr(data,1,12) FROM messages WHERE topic_id=? ORDER BY timestamp,id',(tid,)):
     if len(prefix)!=12 or prefix[1]!=1:raise ValueError('unsupported CDR encapsulation')
     sec,ns=struct.unpack_from('<iI',prefix,4);stream.append({'t':ts*1e-9,'s':sec+ns*1e-9})
    # Check the fast Header prefix against the official type deserializer.
    sample=con.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp,id LIMIT 1',(tid,)).fetchone()
    if sample:
     msg=deserialize_message(sample[0],get_message(typ));assert abs(stamp(msg.header)-stream[shard_start]['s'])<1e-6
     verified.append({'db':db.name,'topic':name,'cdr_header_crosschecked':True})
 for collection in [rows,headers]:
  for stream in collection.values():stream.sort(key=lambda r:r['t'])
 return rows,headers,verified


def source_gaps(stream):
 if len(stream)<2:return []
 return [{'before_receipt':a['t'],'after_receipt':b['t'],'before_source':a['s'],'after_source':b['s'],'source_gap':b['s']-a['s'],'receipt_gap':b['t']-a['t']} for a,b in zip(stream,stream[1:]) if b['s']-a['s']>.25 or b['s']-a['s']<-.001]


def verify_wrapped_frame(folder,gap):
 custom_topic='/sensors/mid360/livox/lidar';pc_topic=custom_topic+'/pointcloud'
 custom=None;cloud=None;receipt=None
 for db in sorted((folder/'bag').glob('*.db3')):
  with sqlite3.connect(db.resolve().as_uri()+'?mode=ro',uri=True) as con:
   for ts,blob in con.execute('SELECT messages.timestamp,messages.data FROM messages JOIN topics ON topics.id=messages.topic_id WHERE topics.name=? AND timestamp>? ORDER BY messages.timestamp,messages.id LIMIT 3',(custom_topic,int((gap['before_receipt']+.5)*1e9))):
    msg=deserialize_message(blob,get_message('livox_ros_driver2/msg/CustomMsg'))
    if custom is None or ts<receipt:custom=msg;receipt=ts
   if custom is not None:
    for ts,blob in con.execute('SELECT messages.timestamp,messages.data FROM messages JOIN topics ON topics.id=messages.topic_id WHERE topics.name=? AND timestamp>? ORDER BY messages.timestamp,messages.id LIMIT 12',(pc_topic,int((gap['before_receipt']+.5)*1e9))):
     msg=deserialize_message(blob,get_message('sensor_msgs/msg/PointCloud2'))
     if abs(stamp(msg.header)-stamp(custom.header))<1e-6:cloud=msg;break
 if custom is None or cloud is None:return {'matched':False}
 field=next(f for f in cloud.fields if f.name=='timestamp');assert field.datatype==8
 absolute=np.ndarray((cloud.width*cloud.height,),dtype='<f8',buffer=cloud.data,offset=field.offset,strides=(cloud.point_step,))
 span=(absolute.max()-absolute.min())*1e-9;maximum=max(p.offset_time for p in custom.points)*1e-9
 return {'matched':True,'custom_deserialized_by_ros':True,'cloud_deserialized_by_ros':True,'points':len(custom.points),'absolute_span_seconds':float(span),'uint32_offset_max_seconds':maximum,'modulo_2pow32_matches':bool(abs(span%(2**32*1e-9)-maximum)<1e-6),'source_header':stamp(custom.header),'receipt':receipt*1e-9}


def analyze(folder,out):
 rows,headers,verified=read_session(folder);print('decoded',folder.name,flush=True)
 odom=rows.get('/robot/odometry',[]);native=rows.get('/sensors/mid360/aft_mapped_to_init',[]);imu=rows.get('/sensors/mid360/livox/imu',[])
 status=rows.get('/neupan_status',[]);internal=rows.get('/fzsd2027_sentry/chassis_cmd',[]);final=rows.get('/red_standard_robot1/cmd_vel',[])
 gaps=source_gaps(imu);first_fault=min([g['before_receipt'] for g in gaps]+[r['t'] for r in native if np.linalg.norm(r['p'])>10 or np.linalg.norm(r['v'])>5]+[float('inf')])
 t0=min(r['t'] for stream in rows.values() for r in stream)
 # Real raw formats are verified only on selected frames, never replayed.
 malformed=[verify_wrapped_frame(folder,g) for g in gaps if g['source_gap']>1.]
 healthy_odom=[r for r in odom if r['t']<first_fault];tt=np.asarray([r['t'] for r in healthy_odom]);ss=np.asarray([r['s'] for r in healthy_odom]);positions=np.asarray([r['p'][:2] for r in healthy_odom]);yaws=np.asarray([r['yaw'] for r in healthy_odom])
 good_internal=[r for r in internal if r['t']<first_fault];it=np.array([r['t'] for r in good_internal]);iv=np.asarray([r['v'][:2] for r in good_internal])
 transform_errors=[]
 for r in final:
  i=int(np.searchsorted(it,r['t'],side='right')-1)
  if i>=0 and r['t']-it[i]<.15 and np.linalg.norm(r['v'][:2])>.1 and np.linalg.norm(iv[i])>.1:transform_errors.append(float(np.linalg.norm(np.asarray(r['v'][:2])+iv[i])))
 motion=[]
 if len(tt)>2 and len(it):
  for lag in np.arange(0,.61,.05):
   actual=[];command=[]
   for j in range(1,len(tt),4):
    k=int(np.searchsorted(ss,ss[j]-.2,side='right')-1)
    if k<0 or not .15<ss[j]-ss[k]<.35:continue
    i=int(np.searchsorted(it,tt[j]-lag,side='right')-1)
    if i<0 or tt[j]-lag-it[i]>.15 or np.linalg.norm(iv[i])<.15:continue
    observed=(positions[j]-positions[k])/(ss[j]-ss[k]);cmd=rotate(iv[i],yaws[j])
    if np.linalg.norm(observed)>3.:continue
    actual.append(observed);command.append(cmd)
   if len(actual)<10:continue
   actual,command=np.asarray(actual),np.asarray(command)
   za=actual[:,0]+1j*actual[:,1];zc=command[:,0]+1j*command[:,1];gain=np.sum(za*np.conj(zc))/np.sum(abs(zc)**2)
   residual=float(np.sqrt(np.mean(abs(za-gain*zc)**2)))
   moving=np.linalg.norm(actual,axis=1)>.06
   angular=[abs(angle(a,b)) for a,b in zip(command[moving],actual[moving])]
   motion.append({'lag_seconds':float(lag),'samples':len(actual),'moving_samples':int(moving.sum()),'direction_fit_valid':bool(moving.sum()>=30 and np.median(np.linalg.norm(actual,axis=1))>.06),'fitted_rotation_deg':math.degrees(math.atan2(gain.imag,gain.real)),'fitted_speed_gain':float(abs(gain)),'fit_residual_mps':residual,'direction_error_deg':percentiles(angular),'actual_speed':percentiles(np.linalg.norm(actual,axis=1)),'command_speed':percentiles(np.linalg.norm(command,axis=1))})
 # Compare rendered command with the first MPC segment at matching message time.
 plans=rows.get('/neupan_plan',[]);pt=np.array([r['t'] for r in plans]);errors=[];mode_seconds={};control_gaps=[]
 for a,b in zip(status,status[1:]):
  if a['t']>=first_fault:continue
  s=a.get('value',{});mode=s.get('mode','unknown');mode_seconds[mode]=mode_seconds.get(mode,0)+min(.5,b['t']-a['t'])
  if not s.get('pose') or not s.get('cmd') or np.linalg.norm(s['cmd'])<.15:continue
  i=int(np.searchsorted(pt,a['t'],side='right')-1)
  if i<0 or a['t']-pt[i]>.25:continue
  xy=plans[i]['xy']
  if len(xy)<2:continue
  v=(np.asarray(xy[1])-xy[0])/.1
  if np.linalg.norm(v)>.15:errors.append(abs(angle(rotate(s['cmd'],s['pose'][2]),v)))
 for a,b in zip(good_internal,good_internal[1:]):
  if b['t']-a['t']>.20:control_gaps.append({'t':a['t']-t0,'seconds':b['t']-a['t']})
 # Check actual output pauses rather than inferring watchdog stops from jitter.
 zero_episodes=[];pending_zero=None
 for r in final:
  if r['t']>=first_fault:break
  i=int(np.searchsorted(it,r['t'],side='right')-1)
  mismatch=(i>=0 and r['t']-it[i]<.3 and np.linalg.norm(iv[i])>.1
            and np.linalg.norm(r['v'][:2])<.01)
  if mismatch:
   if pending_zero is None:pending_zero=r['t']
  elif pending_zero is not None:
   if r['t']-pending_zero>=.025:zero_episodes.append({'t':pending_zero-t0,'seconds':r['t']-pending_zero})
   pending_zero=None
 log=rows.get('/rosout',[]);latencies=[];pending=None
 for r in log:
  if r['node']!='neupan_bridge':continue
  if r['msg'].startswith('new goal ('):pending=r
  if pending and 'reference path rebuilt (new goal' in r['msg']:
   latencies.append({'goal':pending['msg'],'seconds':r['s']-pending['s']});pending=None
 out.mkdir(parents=True,exist_ok=True)
 meta=yaml.safe_load((folder/'bag/metadata.yaml').read_text())['rosbag2_bagfile_information']
 result={'capture':folder.name,'original_bag_read_only':True,'ros_publisher_started':False,'duration_seconds':meta['duration']['nanoseconds']/1e9,'topic_counts':{r['topic_metadata']['name']:r['message_count'] for r in meta['topics_with_message_count']},'first_message_epoch':t0,'healthy_window_seconds':None if not math.isfinite(first_fault) else first_fault-t0,'imu_discontinuities':gaps,'malformed_frame_original_byte_checks':malformed,'header_decoder_crosschecks':verified,'map_final_position':odom[-1]['p'] if odom else None,'native_peak_speed':max([float(np.linalg.norm(r['v'])) for r in native] or [0]),'final_twist_vs_negated_internal_error_mps':percentiles(transform_errors),'command_vs_red_first_segment_error_deg':percentiles(errors),'motion_fit_across_lags':motion,'best_motion_fit':min(motion,key=lambda r:r['fit_residual_mps']) if motion else None,'healthy_mode_seconds':mode_seconds,'control_message_gaps':control_gaps,'goal_reference_latency':latencies,'healthy_solve_ms':percentiles([r['value'].get('solve_ms',float('nan')) for r in status if r['t']<first_fault]),'limitations':['Observed displacement comes from LIO, not independent MCU/chassis or external ground truth. A fitted direction error cannot uniquely identify the receiver frame.','Command/red differences include command filtering and asynchronous publication.','No MCU attitude/joint feedback topics contain messages in these bags.']}
 result['zero_output_with_nonzero_planning_command']=zero_episodes
 (out/(folder.name+'.json')).write_text(json.dumps(result,indent=2)+'\n')
 np.savez_compressed(out/(folder.name+'.npz'),odom_time=tt,odom_position=positions,odom_yaw=yaws,command_time=it,command_body=iv,final_time=np.array([r['t'] for r in final]),final_body=np.array([r['v'][:2] for r in final]))
 print(folder.name,'best',result['best_motion_fit'],'latencies',latencies,'gaps',gaps,flush=True)
 return result


if __name__=='__main__':
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
 results=[analyze(folder,a.out) for folder in sorted(a.root.glob('robot_*')) if (folder/'bag/metadata.yaml').exists()]
 (a.out/'index.json').write_text(json.dumps({'captures':[x['capture'] for x in results],'read_only_original_bag_analysis':True},indent=2)+'\n')
