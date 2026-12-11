"""Bounded travel heading for the optional Gazebo demonstration controller."""
import math


def corridor_direction(velocity,position,path,lookahead=.7):
    """Use the verified route tangent while the whole body enters a tight slot.

    Steering the body towards each lateral MPC correction can swing its corners
    into the jamb even when the centre is clear. Translation still uses the MPC
    velocity. Only the optional simulation heading policy uses this tangent.
    """
    if len(path)<2 or math.hypot(*velocity)<.10:return velocity
    def segment_distance(i):
        ax,ay=path[i];bx,by=path[i+1];dx,dy=bx-ax,by-ay
        fraction=max(0.,min(1.,((position[0]-ax)*dx+(position[1]-ay)*dy)/max(1e-12,dx*dx+dy*dy)))
        return math.hypot(position[0]-ax-fraction*dx,position[1]-ay-fraction*dy)
    start=min(range(len(path)-1),key=segment_distance);end=start+1
    dx,dy=path[end][0]-path[start][0],path[end][1]-path[start][1]
    norm=math.hypot(dx,dy)
    if norm<.01:return velocity
    speed=math.hypot(*velocity)
    return speed*dx/norm,speed*dy/norm


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class TravelHeading:
    def __init__(self, max_rate=1.4, max_accel=4.):
        if not all(math.isfinite(v) and v > 0 for v in (max_rate, max_accel)):
            raise ValueError('heading limits must be finite and positive')
        self.max_rate, self.max_accel = max_rate, max_accel
        self.yaw = None
        self.rate = 0.

    def update(self, world_velocity, measured_yaw, dt):
        vx, vy = world_velocity
        if not all(math.isfinite(v) for v in (vx, vy, measured_yaw, dt)) or dt <= 0:
            raise ValueError('heading input must be finite with positive dt')
        dt = min(dt, .1)
        if self.yaw is None or math.hypot(vx, vy) < .10:
            # A stop/cancel relinquishes motion immediately, including yaw.
            self.yaw, self.rate = measured_yaw, 0.
            return self.yaw
        error = wrap(math.atan2(vy, vx) - self.yaw)
        accel = max(-self.max_accel, min(self.max_accel, 20.*error - 9.*self.rate))
        self.rate = max(-self.max_rate, min(self.max_rate, self.rate + accel*dt))
        self.yaw += self.rate*dt
        return self.yaw

    @staticmethod
    def translation_scale(world_velocity, measured_yaw):
        if math.hypot(*world_velocity) < .10:
            return 1.
        error = wrap(math.atan2(world_velocity[1], world_velocity[0]) - measured_yaw)
        # Retain omni escape while slowing a sharp change until the head turns.
        return .04 + .96*max(0., math.cos(error))**6
