#!/usr/bin/env python3
"""Read-only diagnosis of the recorded v3 run. No ROS or controller writes.

The reference map is used exclusively by this acceptance/audit script. The
counterfactual removes demonstrably false occupied cells to UNKNOWN, never to
free. It is evidence of causality, not an implementable ground-truth filter.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.patches import Circle, Rectangle
from matplotlib.transforms import Affine2D
import numpy as np
from PIL import Image
from scipy import ndimage
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT))
from autonomous_mapper import ExplorerConfig,FrontierPlanner


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=Path(__file__).with_suffix(''))
    args = parser.parse_args()
    prefix = Path(__file__).parent/'exploration_complete_v3'
    archive = np.load(str(prefix)+'.map.npz')
    data = archive['data']
    resolution = float(archive['resolution'])
    origin = archive['origin']
    trace = np.genfromtxt(str(prefix)+'.csv',delimiter=',',names=True)
    pose = np.array([trace['x'][-1],trace['y'][-1]])
    truth_yaml = ROOT/'map/big_arena.yaml'
    truth_cfg = yaml.safe_load(truth_yaml.read_text())
    pixels = np.asarray(Image.open(truth_yaml.parent/truth_cfg['image']))[::-1]
    probability = pixels/255. if truth_cfg.get('negate') else 1.-pixels/255.
    truth = probability>=truth_cfg['occupied_thresh']
    assert data.shape==truth.shape and abs(resolution-truth_cfg['resolution'])<1e-7
    assert np.allclose(origin,truth_cfg['origin'][:2])
    gt_distance,gt_nearest = ndimage.distance_transform_edt(~truth,return_indices=True)
    gt_distance *= resolution
    occupied = data>=65
    false_occupied = occupied&(gt_distance>.10)
    unknown = data<0
    free = (data>=0)&(data<=25)
    planner = FrontierPlanner()
    planner.update_map(data,resolution,origin)
    cx,cy = planner.world_to_cell(pose)
    ready = planner._prepare(pose)
    distances,nearest = ndimage.distance_transform_edt(~occupied,return_indices=True)
    orow,ocol = nearest[:,cy,cx]
    unknown_distance,unknown_nearest = ndimage.distance_transform_edt(~unknown,return_indices=True)
    urow,ucol = unknown_nearest[:,cy,cx]
    labels4,_ = ndimage.label(unknown)
    labels8,_ = ndimage.label(unknown,structure=np.ones((3,3)))
    nearest_occ_xy = planner.cell_to_world((ocol,orow))
    nearest_unknown_xy = planner.cell_to_world((ucol,urow))
    strict_clearance = ndimage.distance_transform_edt(free)*resolution
    cleaned = data.copy()
    cleaned[false_occupied] = -1
    counterfactual = []
    plans = []
    for inflation in (.55,.60,.75):
        for name,grid in [('recorded',data),('false_occupied_to_unknown_audit_only',cleaned)]:
            test = FrontierPlanner(ExplorerConfig(inflation_radius=inflation))
            test.update_map(grid,resolution,origin)
            valid = test._prepare(pose)
            plan = test.select_frontier(pose)
            counterfactual.append({'map':name,'inflation':inflation,'ready':valid,
                'occupied_clearance':float(test.clearance[cy,cx]),'reason':test.last_reason,
                'goal':None if plan is None else list(plan.goal),
                'path_metres':None if plan is None else plan.length,
                'visible_unknown_gain':None if plan is None else plan.information_gain,
                'reachable_cells':int(test.reachable.sum()) if valid else 0})
            if plan is not None and inflation==.55:
                plans.append(plan)
    dt = np.diff(trace['sim'],append=trace['sim'][-1])
    stopped = trace['speed']<.08
    starts = np.flatnonzero(np.diff(np.r_[False,stopped,False].astype(int))==1)
    ends = np.flatnonzero(np.diff(np.r_[False,stopped,False].astype(int))==-1)
    episodes = [{'begin':float(trace['sim'][s]),'end':float(trace['sim'][e-1]),
                 'seconds':float(trace['sim'][e-1]-trace['sim'][s])}
                for s,e in zip(starts,ends) if trace['sim'][e-1]-trace['sim'][s]>.4]
    short = [item for item in episodes if item['seconds']<3.]
    report = {
        'scope':'Offline observer only; no ROS/Gazebo access and no source/controller mutation',
        'inputs_sha256':{str(path.relative_to(ROOT)):hashlib.sha256(path.read_bytes()).hexdigest()
                         for path in [Path(str(prefix)+'.map.npz'),Path(str(prefix)+'.csv'),
                                      Path(str(prefix)+'.json'),truth_yaml.parent/truth_cfg['image'],
                                      ROOT/'autonomous_mapper.py']},
        'last_pose':pose.tolist(),'start_cell':[cx,cy],'start_cell_data':int(data[cy,cx]),
        'recorded_prepare_ready':ready,'recorded_reason':planner.last_reason,
        'nearest_occupied':{'xy':nearest_occ_xy,'distance':float(distances[cy,cx]*resolution),
                            'is_true_obstacle':bool(truth[orow,ocol]),
                            'distance_from_true_obstacles':float(gt_distance[orow,ocol])},
        'truth_center_clearance':float(gt_distance[cy,cx]),
        'sdf_footprint_clearance_from_acceptance_csv':float(trace['static_clearance'][-1]),
        'false_occupied':{'definition':'recorded occupied >.10m from any reference occupied pixel',
                          'cells':int(false_occupied.sum()),'area':float(false_occupied.sum()*resolution**2)},
        'nearest_unknown':{'xy':nearest_unknown_xy,'distance':float(unknown_distance[cy,cx]*resolution),
                           'component_4_cells':int(np.sum(labels4==labels4[urow,ucol])),
                           'component_8_cells':int(np.sum(labels8==labels8[urow,ucol]))},
        'strict_saved_map_current_clearance':float(strict_clearance[cy,cx]),
        'counterfactual':counterfactual,
        'speed_diagnosis':{'duration':float(trace['sim'][-1]-trace['sim'][0]),
                           'moving_above_008_seconds':float(dt[~stopped].sum()),
                           'stopped_below_008_seconds':float(dt[stopped].sum()),
                           'stationary_episodes_over_04s':len(episodes),
                           'short_04_to_3s_episodes':len(short),
                           'short_stop_total_seconds':sum(v['seconds'] for v in short),
                           'three_longest_stops':sorted(episodes,key=lambda e:e['seconds'],reverse=True)[:3],
                           'recorded_goals':82,'recorded_metres_per_goal':169.59/82.},
        'causal_conclusion':'False occupied cells block the explorer; unknown single-cell holes independently block strict saved-map navigation.',
        'recommendation':'Correct the scan height and rebuild the map; do not lower inflation or use the audit truth mask in the controller.'}
    for name in ['frontier_plan_before_fastpath','frontier_plan_after_fastpath']:
        path = Path(__file__).parent/(name+'.json')
        if path.exists():
            report[name] = json.loads(path.read_text())
    args.output.with_suffix('.json').write_text(json.dumps(report,indent=2)+'\n')
    lines = [
        'v3 完整探索离线诊断（只读）',
        '',
        f'最后车位：{pose.tolist()}，本格确认free；_prepare={ready}。',
        f'最近地图occupied：{nearest_occ_xy}，距离{distances[cy,cx]*resolution:.6f}m，',
        f'该点距真实地图障碍{gt_distance[orow,ocol]:.6f}m，属于明确false occupied。',
        f'真实地图中心净空{gt_distance[cy,cx]:.6f}m；SDF旋转车身净空{trace["static_clearance"][-1]:.6f}m。',
        f'总falseoccupied（距GT边界>.10m）：{false_occupied.sum()}格/{false_occupied.sum()*resolution**2:.4f}m²。',
        '',
        '因果反事实：仅将这些错误occupied改为unknown，绝不改free，',
        '.55/.60/.75三种膨胀均可立刻选出合法前沿路线。详见JSON各案例。',
        '这是诊断手段，不是控制器可用的真值过滤方案；应校正高度并重建地图，不能沿用已污染图。',
        '',
        f'独立保存问题：最近unknown为{nearest_unknown_xy}，仅距{unknown_distance[cy,cx]*resolution:.6f}m，',
        f'4/8连通未知孔大小分别{report["nearest_unknown"]["component_4_cells"]}/{report["nearest_unknown"]["component_8_cells"]}格。',
        '这不会造成本次explorer失败（其只膨胀occupied），却会令严格unknown阻塞的PGM导航起点失效。',
        '',
        '效率：',
        f'600sim里移动(>.08m/s){dt[~stopped].sum():.3f}s，停车/近停{dt[stopped].sum():.3f}s；',
        f'83次>=.4s停车中，77次短停合计{sum(v["seconds"] for v in short):.3f}s。',
        '三次最长等待为134.826/46.084/32.017s，共212.927s，对应history中的safe_free_space等待。',
        '82目标、169.59m，平均2.07m/目标。1Hz到点清active再下一tick选目标，会反复停车。',
        '原局部2m gain的log饱和与.55/m距离惩罚、6个邻近候选偏向近处碎洞；单提高ref_speed无济于事。',
        '本轮Frontier已改3.5m已知墙遮挡可见收益、角向/frontier多样候选和收益/行程，保留近目标fallback。',
        '真实测试前不能把这些选点/接续改进当作物理提速已通过。',
        '',
        '性能：direct-line fastpath可省去8个候选中的3次A*，goal/path未变，',
        '但当前v3反事实总选择耗时约.8-.94s，未证实整体加速；仍需物理日志观察handover延迟。',
        '',
        '未知孔后续建议：优先保留所有真实ground hit到world格再去重，并加密同一物理.20m footprint采样，',
        '这两者恢复真实被丢观测、不扩大free假设。先测新地图，再考虑任何传感器足迹模型。',
        '半格(.025m)半径若按格中心覆盖，不会增加邻格；若按相交覆盖，会扩大到未实际测到的邻格。',
        '反例：ground hit在x=-.001，未知薄障碍在x=.010..020；邻域无已见occupied时，.10m guard无法保护',
        '这个尚未被任何射线打中的障碍。把相交邻格直接设confirmed-free并没有充分证据。',
        '不要批量closing已保存unknown；若未来要试，应先离线回放并保留推断/确认的区别，',
        '或在自动探索结束前规划到真实已确认大净空区域停车，手动保存时不得偷偷驾驶或降低PGM净空。',
    ]
    args.output.with_suffix('.txt').write_text('\n'.join(lines)+'\n')
    fig,axes = plt.subplots(1,2,figsize=(13,6),constrained_layout=True)
    extent = [origin[0],origin[0]+data.shape[1]*resolution,
              origin[1],origin[1]+data.shape[0]*resolution]
    for ax,grid,title in zip(axes,[data,cleaned],['Recorded: false occupied blocks the chassis','Audit only: false occupied -> unknown']):
        image = np.zeros_like(grid,dtype=int)
        image[(grid>=0)&(grid<=25)] = 1
        image[grid>=65] = 2
        if grid is data:
            image[false_occupied] = 3
        ax.imshow(image,origin='lower',extent=extent,cmap=ListedColormap(['#d9e0e7','#fbfcfd','#243447','#dc4646']),vmin=0,vmax=3)
        ax.contour(origin[0]+(np.arange(data.shape[1])+.5)*resolution,
                   origin[1]+(np.arange(data.shape[0])+.5)*resolution,truth,[.5],colors='#111111',linewidths=.8)
        yaw=float(trace['yaw'][-1]);rectangle=Rectangle((pose[0]-.30,pose[1]-.25),.6,.5,fill=False,color='#047858',linewidth=2.)
        rectangle.set_transform(Affine2D().rotate_around(*pose,yaw)+ax.transData);ax.add_patch(rectangle)
        for radius,color in [(.55,'#1261a0'),(.75,'#7c3aed')]:
            ax.add_patch(Circle(pose,radius,fill=False,color=color,linestyle='--',linewidth=1.1))
        ax.scatter(*nearest_occ_xy,color='#dc4646',marker='x',s=65,zorder=5)
        ax.scatter(*nearest_unknown_xy,color='#e68a00',marker='*',s=70,zorder=5)
        ax.set(xlim=(pose[0]-2.,pose[0]+2.),ylim=(pose[1]-2.,pose[1]+3.),
               xlabel='x [m]',ylabel='y [m]',title=title)
        ax.set_aspect('equal');ax.grid(alpha=.2)
    if plans:
        path=np.asarray(plans[0].path)
        axes[1].plot(path[:,0],path[:,1],color='#007ac2',linewidth=2.2)
        axes[1].scatter(*plans[0].goal,color='#007ac2',s=35)
    fig.suptitle('v3: physical clearance is sufficient; mapped false obstacles are the blocker')
    fig.savefig(args.output.with_suffix('.png'),dpi=150)
    print(json.dumps({'prepare':ready,'nearest_false_obstacle_m':float(distances[cy,cx]*resolution),
                      'true_center_clearance_m':float(gt_distance[cy,cx]),
                      'strict_unknown_clearance_m':float(strict_clearance[cy,cx]),
                      'report':str(args.output)},indent=2))


if __name__=='__main__':
    main()
