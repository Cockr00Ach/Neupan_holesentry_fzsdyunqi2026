from pathlib import Path
import sys,time,json,math,argparse
import numpy as np
import torch
ARTIFACT=Path(__file__).resolve().parent
sys.path.insert(0,str(ARTIFACT/'runtime_snapshot'))
parser=argparse.ArgumentParser(description='Replay the recorded offline crossing-box benchmark; no ROS/Gazebo.')
parser.add_argument('--output',type=Path,default=ARTIFACT/'replay')
parser.add_argument('--full-matrix',action='store_true',help='also evaluate the two .45 combinations not present in the recorded report')
args=parser.parse_args()
OUTPUT=args.output;OUTPUT.mkdir(parents=True,exist_ok=True)
from global_planner import GlobalPlanner
from neupan import neupan

torch.set_num_threads(1)
torch.set_num_interop_threads(1)
gp=GlobalPlanner(str(ARTIFACT/'map_snapshot.yaml'),.75,.35)

def visible_box(robot,cy):
    along_x=np.linspace(-.3,.3,13)
    along_y=np.linspace(cy-.25,cy+.25,11)
    height=np.array([.12,.28,.44])
    x_face=-.3 if robot[0]<0 else .3
    y_face=cy-.25 if robot[1]<cy else cy+.25
    xy=np.r_[np.column_stack([np.full(len(along_y),x_face),along_y]),
             np.column_stack([along_x,np.full(len(along_x),y_face)])]
    return np.vstack([np.repeat(xy,3,axis=0).T,np.tile(height,len(xy))])

def run(padding,cy0,box_speed):
    torch.manual_seed(0);np.random.seed(0)
    planner=neupan.init_from_yaml(str(ARTIFACT/'planner_snapshot.yaml'));planner.eval()
    state=np.array([[-5.],[0.],[0.]])
    goal=np.array([[5.],[0.],[0.]])
    route=gp.plan(state[:2,0],goal[:2,0])
    planner.update_initial_path_from_waypoints([np.asarray(q).reshape(3,1) for q in route]);planner.reset()
    dt=.05;velocity=np.zeros(2);min_clearance=math.inf;collided=False;path=0.;previous=state[:2,0].copy();traces=[];solves=[]
    t=0.;arrived=False
    for index in range(600):
        t=index*dt;cy=min(2.4,cy0+box_speed*t)
        cloud=visible_box(state[:,0],cy)
        known=gp.nearby_surface(state[:2,0],5.,.25)
        if known.shape[1]: cloud=np.hstack([cloud,known])
        if padding: cloud=gp.expand_unknown_points(cloud,padding=padding)
        started=time.perf_counter()
        with torch.no_grad(): action,info=planner(state,cloud)
        solves.append(1000*(time.perf_counter()-started))
        distance=float(np.linalg.norm(goal[:2,0]-state[:2,0]))
        if distance<=.35:
            arrived=True;break
        command=action[:,0].astype(float)
        if distance<1.5:
            cap=min(.55,max(.15,.9*distance));command*=min(1.,cap/max(np.linalg.norm(command),1e-9))
        command*=min(1.,2./max(np.linalg.norm(command),1e-9))
        target=velocity+dt/(.10+dt)*(command-velocity)
        velocity+=np.clip(target-velocity,-2.*dt,2.*dt)
        velocity=gp.constrain_velocity(state[:2,0],velocity,velocity)
        state[:2,0]+=velocity*dt
        path+=float(np.linalg.norm(state[:2,0]-previous));previous=state[:2,0].copy()
        cy_next=min(2.4,cy0+box_speed*(t+dt))
        dx,dy=abs(state[0,0]),abs(state[1,0]-cy_next)
        clearance=math.hypot(max(0.,dx-.6),max(0.,dy-.5))
        min_clearance=min(min_clearance,clearance)
        collided |= dx<.6 and dy<.5
        traces.append([t,*state[:2,0],cy_next,clearance,*velocity])
        md=float(planner.min_distance)
        target_speed=2. if not math.isfinite(md) or md>=.8 else max(.6,2.*max(0.,md)/.8)
        planner.set_reference_speed(target_speed)
    result={'padding':padding,'box_start_y':cy0,'box_speed':box_speed,'arrived':arrived,'seconds':round(t,2),'min_clearance':round(min_clearance,4),'collided':bool(collided),'path_m':round(path,3),'max_lateral':round(max((abs(row[2]) for row in traces),default=0.),3),'solve_p95_ms':round(float(np.percentile(solves,95)),2)}
    np.savetxt(OUTPUT/f'unknown_padding_{padding}_{cy0}_{box_speed}.csv',np.asarray(traces),delimiter=',',header='sim,x,y,box_y,clearance,vx,vy',comments='')
    print(json.dumps(result),flush=True)
    return result


if __name__ == '__main__':
    runs=[(y,p) for y in (-2.4,-2.0,-2.8) for p in (0.,.25)]
    runs.extend([(y,.35) for y in (-2.4,-2.0,-2.8)])
    runs.append((-2.8,.45))
    if args.full_matrix:
        runs.extend([(-2.4,.45),(-2.0,.45)])
    results=[run(padding,y,.8) for y,padding in runs]
    (OUTPUT/'results.json').write_text(json.dumps(results,indent=2)+'\n')
