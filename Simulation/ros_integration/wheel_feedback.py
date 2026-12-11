"""Signed, independent left/right wheel-speed feedback for simulation and hardware migration."""
import math
from motor_limits import TRACK_WIDTH_M, WHEEL_RADIUS_M


def clamp(v,lo,hi):
    return max(lo,min(hi,v))


class WheelPI:
    def __init__(self,kp=.45,ki=1.6):
        self.kp=kp
        self.ki=ki
        self.gain=1.0
        self.integral=0.
        self.last_command=0.
        self.older_command=0.

    def reset(self):
        self.integral=0.
        self.last_command=self.older_command=0.

    def observe(self,measured):
        # Estimate the steady drive gain only when the recent command is stable.
        # A lower gain means increased effort is required to achieve a wheel speed.
        if abs(self.last_command)>.10 and abs(self.last_command-self.older_command)<.035:
            ratio=measured/self.last_command
            if .55<=ratio<=1.20:
                self.gain=clamp(.88*self.gain+.12*ratio,.65,1.05)

    def compute(self,target,measured,dt,limit):
        error=target-measured
        candidate=clamp(self.integral+error*dt,-.12,.12)
        feedforward=target/self.gain
        raw=feedforward+self.kp*error+self.ki*candidate
        if -limit<=raw<=limit or (raw>limit and error<0) or (raw< -limit and error>0):
            self.integral=candidate
        out=clamp(feedforward+self.kp*error+self.ki*self.integral,-limit,limit)
        self.older_command,self.last_command=self.last_command,out
        return out


class DualWheelPI:
    def __init__(self):
        self.left,self.right=WheelPI(),WheelPI()
        self.last_targets=(0.,0.)

    def reset(self):
        self.left.reset()
        self.right.reset()
        self.last_targets=(0.,0.)

    def compute(self,v,w,left_measured,right_measured,dt,rpm_limit):
        if not all(map(math.isfinite,(v,w,left_measured,right_measured,dt))) or not 0<=dt<=.5:
            self.reset()
            return 0.,0.
        if abs(v)+abs(w)<1e-9:
            self.reset()
            return 0.,0.
        limit=2*math.pi*WHEEL_RADIUS_M*rpm_limit/60.
        self.left.observe(left_measured)
        self.right.observe(right_measured)
        desired=(v-.5*TRACK_WIDTH_M*w,v+.5*TRACK_WIDTH_M*w)
        # Preserve desired curvature when either motor reaches its available
        # loaded speed; reserve room for feedback rather than forcing one wheel
        # to saturate and letting the other wheel pull the car off course.
        available=(limit*min(1.,self.left.gain),limit*min(1.,self.right.gain))
        scale=min(1.,*(a/abs(t) for t,a in zip(desired,available) if abs(t)>1e-9))
        targets=tuple(t*scale for t in desired)
        self.last_targets=targets
        l=self.left.compute(targets[0],left_measured,dt,limit)
        r=self.right.compute(targets[1],right_measured,dt,limit)
        return (l+r)/2.,(r-l)/TRACK_WIDTH_M
