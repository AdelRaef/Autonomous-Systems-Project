"""Stationary gyro bias estimator and calibrated camera ground projection."""
import math
from statistics import mean, pstdev

PITCH=math.radians(25.22)
HEIGHT=.135384
CAMERA_X=.275961
HFOV=math.radians(53.5)

class GyroCalibration:
    def __init__(self):
        self.samples=[]
        self.start=None
        self.bias=None
    def observe(self,stamp,rate,left,right):
        if self.bias is not None:
            return self.bias
        if not all(map(math.isfinite,(stamp,rate,left,right))) or max(abs(left),abs(right))>.015 or abs(rate)>.15:
            self.samples.clear()
            self.start=None
            return None
        if self.start is None: self.start=stamp
        self.samples.append(rate)
        if stamp-self.start>=.6 and len(self.samples)>=20:
            if pstdev(self.samples)<=.035:
                self.bias=mean(self.samples)
            else:
                self.samples.clear()
                self.start=None
        return self.bias

def observed_y(error,heading,lane_center):
    lateral=error*math.tan(HFOV/2)*HEIGHT/math.sin(PITCH)
    forward=HEIGHT/math.tan(PITCH)+CAMERA_X
    return lane_center+(lateral+math.tan(heading)*forward+.000102)*math.cos(heading)

def endpoint_world_distance(row,x_pixel,h,w,heading,hfov=HFOV):
    focal=w/(2*math.tan(hfov/2))
    v=(row-h/2)/focal
    down=math.sin(PITCH)+v*math.cos(PITCH)
    if down<=0: return math.nan
    # The tape's visual surface is 8.5 mm above the world ground plane.
    tape_height=HEIGHT-.0085
    forward=tape_height*(math.cos(PITCH)-v*math.sin(PITCH))/down+CAMERA_X
    lateral=tape_height*(x_pixel-w/2)/(focal*down)
    return forward*math.cos(heading)-lateral*math.sin(heading)
