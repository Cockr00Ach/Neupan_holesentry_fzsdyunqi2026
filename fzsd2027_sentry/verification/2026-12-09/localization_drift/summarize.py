"""Summarize extracted bag records and independently validate malformed frame times."""
import os
os.environ.setdefault('MPLCONFIGDIR','/tmp/drift-mpl')
import json, pathlib, sqlite3
from datetime import datetime, timezone, timedelta
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2

OUT=pathlib.Path(__file__).resolve().parent
ROOT=OUT.parents[2]
TZ=timezone(timedelta(hours=8))
def local(t):return datetime.fromtimestamp(t,TZ).isoformat(timespec='milliseconds')
fig,axes=plt.subplots(2,2,figsize=(13,7.5),layout='constrained')
findings=[]
for col,f in enumerate(sorted(OUT.glob('robot*.json'))):
    j=json.loads(f.read_text()); rs=j['rows'];t0=j['t0']
    imu=rs['/sensors/mid360/livox/imu'];lidar=rs['/sensors/mid360/livox/lidar']
    lio=rs['/sensors/mid360/aft_mapped_to_init'];mapped=rs['/robot/odometry']
    ii=int(np.argmax(np.diff([r['s'] for r in imu]))); before,after=imu[ii:ii+2]
    malformed=max(lidar,key=lambda r:r['offset_max'])
    con=sqlite3.connect(f'file:{ROOT}/recordings/{f.stem}/bag/bag_0.db3?mode=ro',uri=True)
    pc_span=None
    for ts,b in con.execute("select timestamp,data from messages join topics on topics.id=messages.topic_id where topics.name='/sensors/mid360/livox/lidar/pointcloud'"):
        m=deserialize_message(b,PointCloud2)
        if abs(m.header.stamp.sec+m.header.stamp.nanosec*1e-9-malformed['s'])>1e-6:continue
        ff=next(x for x in m.fields if x.name=='timestamp')
        points=np.ndarray((m.width*m.height,),dtype='<f8',buffer=m.data,offset=ff.offset,strides=(m.point_step,))
        pc_span=float((points.max()-points.min())*1e-9)
        assert abs((pc_span % (2**32*1e-9))-malformed['offset_max'])<1e-6
        assert len(points)==malformed['count']
        break
    assert pc_span is not None
    tf=rs['/tf:map->odom'];tf_delta=np.ptp(np.array([r['p']+r['q'] for r in tf]),axis=0)
    assert np.max(tf_delta)==0
    first=next(r for r in lio if r['t']>=after['t'] and np.linalg.norm(r['p'])>10)
    state=rs['/robot/sensors/status']
    info=dict(bag=f.stem,start_local=local(t0),duration=imu[-1]['t'],
              imu_gap_seconds=after['s']-before['s'],last_imu_local=local(before['s']),resume_local=local(after['s']),
              malformed_frame=dict(receipt_local=local(t0+malformed['t']),header_local=local(malformed['s']),
                                   points=malformed['count'],absolute_span_seconds=pc_span,custom_offset_max_seconds=malformed['offset_max']),
              first_bad_raw=dict(receipt_local=local(t0+first['t']),position=first['p'],speed=float(np.linalg.norm(first['v']))),
              last_raw_position=lio[-1]['p'],last_map_position=mapped[-1]['p'],map_odom_max_variation=float(np.max(tf_delta)),
              initialpose_messages=len(rs.get('/initialpose',[])),
              status_start=state[0]['value'],status_end=state[-1]['value'],
              max_final_command_speed=max(float(np.linalg.norm(r['v'])) for r in rs['/red_standard_robot1/cmd_vel']))
    findings.append(info)
    top=axes[0,col]
    for n,(name,y) in enumerate([('/sensors/mid360/livox/imu',3),('/sensors/mid360/livox/lidar',2),('/sensors/mid360/aft_mapped_to_init',1),('/robot/odometry',0)]):
        top.scatter([r['t'] for r in rs[name]],[y]*len(rs[name]),s=3,label=name)
    top.axvspan(before['t'],after['t'],color='red',alpha=.12)
    top.set(xlim=(0,22),yticks=[0,1,2,3],yticklabels=['map odometry','raw LIO','raw LiDAR','raw IMU'],
            xlabel='Seconds since first bag message',title=info['start_local'][11:23]+' (UTC+8)')
    top.text((before['t']+after['t'])/2,3.45,f"{info['imu_gap_seconds']:.3f} s gap",ha='center',color='#a12727')
    top.set_ylim(-.5,3.9);top.grid(alpha=.2)
    bottom=axes[1,col]
    for data,label in [(lio,'Raw Point-LIO'),(mapped,'Map odometry')]:
        p=np.array([r['p'] for r in data]);dist=np.linalg.norm(p[:,:2]-p[0,:2],axis=1)
        tt=np.array([r['t'] for r in data]);xx=[];yy=[]
        for index in range(len(data)):
            if index and tt[index]-tt[index-1]>.2:xx.append(np.nan);yy.append(np.nan)
            xx.append(tt[index]);yy.append(dist[index])
        bottom.plot(xx,yy,label=label,linewidth=1.5)
    bottom.axvspan(before['t'],after['t'],color='red',alpha=.12)
    bottom.set(yscale='symlog',ylim=(0,5000),xlabel='Seconds since first bag message',ylabel='Horizontal displacement (m)')
    bottom.grid(alpha=.2);bottom.legend()
fig.suptitle('NIC link loss -> LiDAR / IMU gap -> Point-LIO divergence',fontsize=16)
fig.savefig(OUT/'drift_timeline.png',dpi=160)
(OUT/'findings.json').write_text(json.dumps(findings,indent=2,ensure_ascii=False))
lines=['最新两份 rosbag 定位漂移分析（北京时间 UTC+8）',
       '结论：网口断链导致 MID360 雷达和 IMU 同时中断，恢复后的跨断档点云及长时间无惯性观测触发 Point-LIO 发散。',
       '确定性边界：链路中断已由本机历史内核日志确认；具体是网线、接头、供电、交换机还是网卡/PHY，现有数据无法唯一判定。',
       '内核记录：05:01:50.494 enp3s0 Link Down，05:01:56.072 Link Up；05:07:31.876 Link Down，05:07:37.483 Link Up。',
       '两次断链都紧接在 IMU 出现运动/振动之后；恢复后的原始 IMU 基本静止，但 LIO 输出仍然异常。运动相关接触问题值得优先排查，不能据此唯一判断硬件部件。',
       '']
for info in findings:
    lines += [info['bag'],f"首条 bag 消息：{info['start_local']}，时长约 {info['duration']:.3f} 秒。",
              f"IMU 断档：{info['last_imu_local']} 至 {info['resume_local']}，{info['imu_gap_seconds']:.6f} 秒。",
              f"恢复后的异常点云：{info['malformed_frame']}",f"首次明显发散的原始 LIO：{info['first_bad_raw']}",
              f"末帧 map 位姿 XYZ：{info['last_map_position']}",
              f"map->odom 全程变化：{info['map_odom_max_variation']}；录包内 initialpose 消息：{info['initialpose_messages']}。",
              f"最终速度话题最大平移命令：{info['max_final_command_speed']:.3f} m/s。",
              '']
lines += ['已核对的本地代码：',
          'livox_ros_driver2/src/lddc.cpp:360 将绝对点时间减去帧首时间后强制转换 uint32；纳秒偏移超过 4.294967296 秒会回绕。',
          '本次同帧 PointCloud2 的 64 位点时间跨度分别约 5.678 / 5.690 秒，CustomMsg 中变成约 1.383 / 1.395 秒，数值与回绕一致。',
          'point_lio/src/li_initialization.cpp:278 使用帧首时间加最大 offset 作为帧末时间，未拦截异常跨度。',
          'point_lio/src/laserMapping.cpp:675,705 直接用时间差预测，所查路径未对秒级缺测进行故障锁定和重初始化。',
          '两份录制的 mid360.yaml 及运行状态均显示 require_lio_motion_check=false，require_inertial_rotation_check=false。',
          '适配器因此接受了恢复后时间新鲜、但位置和速度已失真的 LIO；第一份 ready 重新变为 true 并持续转发发散位姿。',
          '第二份在恢复约 0.15 秒后 LIO 时间戳回退约 108 微秒，PoseHistory 将其视为 clock reset；map 输出随后停止，最后发布的位置已错误。',
          'IMU 静止加速度模长约 0.992（g 单位），acc_norm=1 与数据匹配；本次不支持将单位错误作为首因。',
          '',
          '优先处理：',
          '1. 排查并修复雷达以太网物理链路：网线/航空接头锁紧、线缆拉力、供电接触及压降、交换机/网口。运动前后观察内核 Link Down/Up。',
          '2. 驱动断流恢复时丢弃跨断档残帧，重新建立帧时间基准，拒绝异常点时间跨度；避免只改成更大的整数后继续将跨秒帧交给 LIO。',
          '3. LIO 对雷达/IMU 大时间间隔停止输出有效定位，清理队列并重新初始化/重新对齐；不能跨 5.7 秒空窗继续积分。',
          '4. 增加针对断流恢复的定位健康门控；运动校验当前关闭是故障传播因素，修改应结合实车最大运动范围验证。',
          '',
          '只进行了离线解包和只读日志检查；未回放 bag、启动 ROS 节点或修改实车运行配置。',
          '外部格式核对：https://github.com/Livox-SDK/livox_ros_driver2/blob/master/msg/CustomPoint.msg',
          'Point-LIO 同步及 IMU 单位要求：https://github.com/hku-mars/Point-LIO']
(OUT/'report.txt').write_text('\n'.join(lines)+'\n')
print(json.dumps([{k:v for k,v in f.items() if not k.startswith('status_')} for f in findings],ensure_ascii=False,indent=2))
