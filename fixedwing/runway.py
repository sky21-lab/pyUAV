"""Straight, still-air simulation profiles with a flat runway at NED down = 0."""

import numpy as np

from .model import loads, rotation, step
from .sensors import DT


class Runway:
    """Keep one plant, estimator and PID state across all airborne phases."""

    def __init__(self, scenario, point, x, ctrl):
        self.s = scenario
        self.t = point
        self.events = []
        self.touchdown = None
        self.accel = None
        self.speed = point.speed
        self.height = -x[2]
        if scenario.profile == "landing":
            self.enter("descent", 0, x)
        else:
            x[:] = 0
            self.height = 0
            ctrl.state[5] = 0
            self.accel = 0
            self.enter("takeoff", 0, x)

    def enter(self, phase, time, x):
        self.phase = phase
        self.events.append(dict(phase=phase, time=time, north=x[0], height=-x[2],
                                speed=float(np.linalg.norm(x[6:9]))))

    def command(self, time, x, feedback, ctrl, wind):
        s = self.s
        if self.phase in ("rollout","stopped"):
            return (self.speed, 0., 0.), np.zeros(4), False
        pitch = None
        bias = 0.
        if self.phase == "takeoff":
            pitch = 0.
            if x[6] >= .85*s.speed:
                pitch = self.t.x[4] + .08
        else:
            climbing = self.phase in ("climb","cruise")
            target = s.speed + (s.speed_step if climbing else 0)
            slew = DT*s.speed_rate
            self.speed += np.clip(target-self.speed,-slew,slew) if slew else target-self.speed
            rate = s.height_rate or 1.5
            if self.phase == "climb":
                bias = .08*max(0.,1-(time-self.events[-1]["time"]))
                self.height = min(s.altitude, self.height+DT*rate)
                if (self.height == s.altitude and abs(-x[2]-s.altitude)<1
                        and abs(np.linalg.norm(x[6:9])-target)<.5):
                    self.enter("cruise", time, x)
            elif self.phase == "cruise":
                if s.profile == "full" and time-self.events[-1]["time"] >= s.cruise_time:
                    self.enter("descent", time, x)
            else:
                if self.phase == "descent" and -x[2] <= 3:
                    self.enter("flare", time, x)
                if self.phase == "flare":
                    rate = min(rate, .5)
                # A small negative reference allows the trajectory to cross the surface.
                self.height = max(-1., self.height-DT*rate)
        ref = (self.speed, self.height, 0.)
        cmd, limited = ctrl.command(feedback,wind,ref,ground_pitch=pitch,pitch_bias=bias)
        return ref, cmd, limited

    def advance(self, a, x, cmd, wind, time):
        if self.accel is not None:
            return self.ground_step(a,x,cmd,time)
        landing = self.phase in ("descent","flare")
        y = step(a,x,cmd,wind,DT,allow_contact=landing)
        if y[2] >= 0:
            if self.phase != "flare":
                raise ValueError("Ground contact before flare")
            velocity = rotation(*y[3:6]) @ y[6:9]
            self.touchdown = dict(sink=velocity[2],pitch_deg=np.degrees(y[4]),roll_deg=np.degrees(y[3]))
            self.enter("rollout", time, y)
            self.accel = 0.
            self.speed = max(0.,velocity[0])
            self.constrain(y,self.speed)
        return y

    @staticmethod
    def constrain(y,speed):
        y[[2,3,5,7,9,11]] = 0.
        y[6:9] = rotation(0.,y[4],0.)[0]*speed

    def ground_step(self,a,x,cmd,time):
        if self.phase == "stopped":
            self.accel = 0.
            return x
        y = x.copy()
        v = float(np.linalg.norm(x[6:9]))
        if self.phase == "takeoff":
            if v < 1e-5:
                forward, down, moment = a.prop*(a.k_motor*cmd[0])**2, a.mass*a.gravity, 0.
            else:
                R = rotation(*x[3:6])
                force = loads(a,x,cmd,R=R)
                forward,_,down = R @ force[:3]
                moment = force[4]
            # Constrained pitch rotation, rolling resistance proportional to wheel load.
            accel = (forward - .025*max(0.,down))/a.mass
            y[10] = np.clip(x[10] + DT*moment/a.Jy, -.4, .4)
            y[4] = max(0., x[4]+DT*y[10])
            if not y[4]:
                y[10]=0.
            if down < 0 and v >= .85*self.s.speed:
                self.enter("climb",time,x)
                self.accel = None
                return step(a,x,cmd,dt=DT)
        else:
            accel = -3.
            y[4] = max(0.,x[4]-.25*DT)
            y[10] = (y[4]-x[4])/DT
        speed = max(0.,v+DT*accel)
        y[0] += .5*DT*(v+speed)
        self.accel = (speed-v)/DT
        self.constrain(y,speed)
        if self.phase == "rollout":
            self.speed = speed
            if not speed:
                self.enter("stopped",time,y)
        return y

    def report(self, tests):
        target = "cruise" if self.s.profile == "takeoff" else "stopped"
        tests.append(["Profile incomplete", int(self.phase!=target),0,"flag"])
        if self.touchdown:
            tests.append(["Touchdown sink rate",abs(self.touchdown["sink"]),1.,"m/s"])
            tests.append(["Touchdown bank",abs(self.touchdown["roll_deg"]),5.,"deg"])
        return dict(events=self.events,touchdown=self.touchdown)
