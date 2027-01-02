"""Offline Pure Pursuit geometry only. No ROS or actuator interface."""
import math
import numpy as np
from scripts.car1_geometry import load_geometry

G = load_geometry()


def pursuit(points, offset, limit=G["max_curvature"]):
    # offset is vehicle origin forward of rear axle in metres.
    if len(points)<2 or not np.isfinite(points).all():
        return 'empty', 0.
    if math.hypot(*points[0])>.08 or math.hypot(*points[-1])<.20:
        return 'end/origin', 0.
    lookahead=None
    prev=points[0]
    for x,y in points[1:]:
        if x < -.001 or x<prev[0]-.002 or math.hypot(x-prev[0],y-prev[1])>.1:
            return 'reverse/gap', 0.
        prev=x,y
        if lookahead is None and math.hypot(x,y)>=.60:
            lookahead=(x,y)
    x,y=lookahead or points[-1]
    x+=offset
    if x<=.10:
        return 'behind', 0.
    k=2*y/(x*x+y*y)
    if abs(k)>limit:
        return 'curvature', 0.
    return 'ready', k
