"""Coupled tracking limiter: identical math to slewStep() in src/track.cpp.

desired velocity = goal velocity + closing velocity toward the goal (capped at sqrt(2*a*L)
so it can always brake), then |v| <= vmax and |dv| <= accel*dt on the (yaw, tilt) vector.
Carrying the goal's velocity means no steady lag on smooth paths; the limits only bite on
jumps. Both axes share one speed, so they start, move and arrive together.
"""

import math


def track_step(cmd, vel, goal, goal_vel, vmax, accel, dt):
    """Returns new (cmd, vel), each a 2-list."""
    e = [goal[0] - cmd[0], goal[1] - cmd[1]]
    L = math.hypot(*e)
    still = goal_vel[0] == 0.0 and goal_vel[1] == 0.0
    dv_max = accel * dt
    if still and (L < 1e-4 or (L < 0.01 and math.hypot(*vel) <= 2 * dv_max)):
        return list(goal), [0.0, 0.0]
    v_close = min(math.sqrt(2 * accel * L), vmax) if L > 1e-6 else 0.0
    v_des = [goal_vel[i] + (e[i] / L * v_close if L > 1e-6 else 0.0) for i in range(2)]
    s = math.hypot(*v_des)
    if s > vmax:
        v_des = [v * vmax / s for v in v_des]
    dv = [v_des[i] - vel[i] for i in range(2)]
    n = math.hypot(*dv)
    if n > dv_max:
        dv = [d * dv_max / n for d in dv]
    vel = [vel[0] + dv[0], vel[1] + dv[1]]
    step = [vel[0] * dt, vel[1] * dt]
    if still and step[0] * e[0] + step[1] * e[1] >= L * L:
        return list(goal), [0.0, 0.0]
    return [cmd[0] + step[0], cmd[1] + step[1]], vel
