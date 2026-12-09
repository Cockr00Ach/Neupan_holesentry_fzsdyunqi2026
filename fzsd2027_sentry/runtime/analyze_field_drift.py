#!/usr/bin/env python3
"""Recheck imported bag-derived rows and kernel log, without replay/publishers.

Raw .db3 files are not present in this checkout; this cannot independently
validate the original CDR decoder or the absolute per-point timestamps.
"""
from pathlib import Path
from datetime import datetime,timezone,timedelta
import json,re
import numpy as np
ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT/'verification/2026-12-09/localization_drift'
OUT=ROOT/'verification/2026-12-09/drift_recheck';OUT.mkdir(parents=True,exist_ok=True)
def local(stamp):return datetime.fromtimestamp(float(stamp),timezone(timedelta(hours=8))).isoformat(timespec='milliseconds')
links=[]
for line in (SOURCE/'kernel.log').read_text().splitlines():
 match=re.match(r'([\d.]+).*NIC Link is (Down|Up)(.*)',line)
 if match:links.append({'time':float(match[1]),'local':local(float(match[1])),'state':match[2],'detail':match[3].strip()})
reports=[]
for path in sorted(SOURCE.glob('robot_*.json')):
 capture=json.loads(path.read_text());rows=capture['rows'];t0=capture['t0']
 imu=rows['/sensors/mid360/livox/imu'];lidar=rows['/sensors/mid360/livox/lidar'];lio=rows['/sensors/mid360/aft_mapped_to_init']
 k=int(np.argmax(np.diff([r['s'] for r in imu])));before,after=imu[k:k+2]
 a,b=before['s'],after['s'];resume=after['t'];window=lio_window=[r for r in lio if r['t']>=resume-.02]
 first_bad=next((r for r in window if np.linalg.norm(r['v'])>5. or np.linalg.norm(r['p'])>5.),None)
 frame=next((r for r in lidar if r['t']>=before['t']+.5),None)
 tf=rows.get('/tf:map->odom',[])
 tf_delta=max([np.linalg.norm(np.asarray(r['p'])-tf[0]['p'])+np.linalg.norm(np.asarray(r['q'])-tf[0]['q']) for r in tf] or [0.])
 commands=rows.get('/red_standard_robot1/cmd_vel',[])
 still=[r for r in imu if resume+.2<=r['t']<=resume+1.2]
 state=rows.get('/robot/sensors/status',[])
 result={'capture':path.stem,'source':'imported decoded bag rows; raw SQLite bag not available locally','start_local':local(t0),
  'imu_source_gap_seconds':b-a,'imu_receipt_gap_seconds':after['t']-before['t'],
  'last_imu_local':local(a),'resume_local':local(b),
  'corresponding_kernel_events':[r for r in links if a-.1<=r['time']<=b+.1],
  'first_resumed_lidar':frame,
  'first_bad_native_lio':first_bad,
  'first_bad_delay_after_imu_resume_seconds':None if first_bad is None else first_bad['t']-resume,
  'final_map_xyz':rows['/robot/odometry'][-1]['p'],
  'peak_native_lio_speed':max(float(np.linalg.norm(r['v'])) for r in lio),
  'peak_final_command_translation':max([float(np.linalg.norm(r['v'][:2])) for r in commands] or [0.]),
  'map_odom_max_translation_plus_quaternion_change':tf_delta,'initialpose_message_count':len(rows.get('/initialpose',[])),
  'post_resume_gyro_norm_median':float(np.median([np.linalg.norm(r['w']) for r in still])),
  'post_resume_acceleration_g_norm_median':float(np.median([np.linalg.norm(r['a']) for r in still])),
  'last_sensor_status':state[-1]['value'] if state else None,
  'custom_offset_oversized':bool(frame and frame['offset_max']>.25),
  'limitations':'Kernel and decoded rows are imported evidence. Absolute point span and uint32 wrap values from original PointCloud2 require the missing raw bag for independent byte-level validation.'}
 reports.append(result)
(OUT/'report.json').write_text(json.dumps({'physical_hardware_tested':False,'ros_replay_performed':False,'captures':reports,'link_events':links},indent=2)+'\n')
for r in reports:print(r['capture'],r['imu_source_gap_seconds'],r['first_bad_delay_after_imu_resume_seconds'],r['peak_native_lio_speed'],r['corresponding_kernel_events'])
