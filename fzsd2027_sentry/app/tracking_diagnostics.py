"""Compare map-frame vectors without assuming an independently measured chassis yaw."""
import math
import numpy as np


def angle_error(a,b):
    if a is None or b is None or min(np.linalg.norm(a),np.linalg.norm(b))<.10:return None
    return round(math.degrees(math.atan2(a[0]*b[1]-a[1]*b[0],float(np.dot(a,b)))),1)


def snapshot(pose,body_command,history,prediction,now):
    if pose is None:return {}
    yaw=float(np.asarray(pose).reshape(-1)[2]);c,s=math.cos(yaw),math.sin(yaw)
    vx,vy=body_command;command=np.array([c*vx-s*vy,s*vx+c*vy])
    observed=None;predicted=None
    entries=list(history)
    if len(entries)>1 and -.1<=now-entries[-1][0]<=.35:
        last=entries[-1];i=int(np.searchsorted([r[0] for r in entries],last[0]-.20,side='right')-1)
        if i>=0:
            dt=last[0]-entries[i][0]
            if .1<=dt<=.5:observed=(np.asarray(last[1:3])-entries[i][1:3])/dt
    if prediction and len(prediction)>1:
        predicted=(np.asarray(prediction[1]).reshape(-1)[:2]-np.asarray(prediction[0]).reshape(-1)[:2])/.1
    def serial(v):return None if v is None or not np.isfinite(v).all() else [round(float(x),4) for x in v]
    return {'command_world':serial(command),'position_velocity_world':serial(observed),
            'prediction_velocity_world':serial(predicted),
            'command_to_prediction_deg':angle_error(command,predicted),
            'command_to_position_deg':angle_error(command,observed),
            'position_source':'navigation odometry displacement; not independent MCU feedback'}
