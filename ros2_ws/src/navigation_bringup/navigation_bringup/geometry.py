"""Standoff goal in a common map frame."""
import math


def standoff(robot,person,distance):
    if not all(math.isfinite(v) for v in (*robot,*person,distance)) or distance<=0:
        raise ValueError('Finite positions and positive standoff required')
    dx,dy=person[0]-robot[0],person[1]-robot[1]
    length=math.hypot(dx,dy)
    if length<=distance+.1:
        return None
    return person[0]-distance*dx/length,person[1]-distance*dy/length,math.atan2(dy,dx)


def ackermann_limit(v,w,min_turn_radius_m,max_angular_rps,min_speed_mps=1e-3):
    """Project a Nav2 twist onto what a car-like chassis can execute.

    |w| <= |v|/R_min (no tighter curve than the steering allows), |w| <= max_angular,
    and no rotation without forward/backward speed. min_turn_radius_m <= 0 disables
    the curvature limit (differential bases).
    """
    if not all(math.isfinite(x) for x in (v,w,min_turn_radius_m,max_angular_rps)) or max_angular_rps<=0:
        raise ValueError('Finite velocities and positive angular limit required')
    if min_turn_radius_m>0:
        if abs(v)<min_speed_mps:
            return 0.,0.
        bound=abs(v)/min_turn_radius_m
        w=max(-bound,min(bound,w))
    return v,max(-max_angular_rps,min(max_angular_rps,w))


def goal_xy_yaw(frame_id,position,orientation,expected_frame):
    """Validate a planar navigation goal; returns (x, y, yaw) or raises ValueError."""
    x,y,z=position;qx,qy,qz,qw=orientation
    if frame_id!=expected_frame:
        raise ValueError('goal_frame_must_be_'+expected_frame)
    if not all(math.isfinite(a) for a in (x,y,z,qx,qy,qz,qw)):
        raise ValueError('goal_not_finite')
    norm=math.sqrt(qx*qx+qy*qy+qz*qz+qw*qw)
    if abs(norm-1)>1e-2:
        raise ValueError('goal_orientation_not_unit')
    if abs(qx)>1e-2 or abs(qy)>1e-2:
        raise ValueError('goal_orientation_not_planar')
    if max(abs(x),abs(y))>1e3:
        raise ValueError('goal_out_of_range')
    return x,y,2*math.atan2(qz,qw)
