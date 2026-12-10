"""Short camera-anchored waypoints, tracked with wheel odometry and IMU.

No arena map, ground truth or route publication. Each short maneuver uses its own local anchor, created after a successful
box photo. Wheel odometry describes the axle;
the CAD base origin is 5.1 cm ahead of that axle.
"""
import math
from image_servo import wrap,clamp

class GapAssist:
    def __init__(self,odom,yaw,center,normal):
        ox,oy,oa=odom;self.origin=(ox,oy);self.yaw0=yaw;self.rotation=wrap(yaw-oa);self.previous_odom=odom;self.previous_imu_yaw=yaw;self.axle_position=(0.,0.)
        cs,sn=math.cos(yaw),math.sin(yaw)
        cx=cs*center[0]-sn*center[1];cy=sn*center[0]+cs*center[1]
        nx,ny=math.cos(normal),math.sin(normal)
        self.points=[(-.06*cs,-.06*sn,True),
                     (cx-.36*nx,cy-.36*ny,False),
                     (cx+.20*nx,cy+.20*ny,False)]
        self.index=0;self.turning=True;self.position=(0.,0.);self.best=math.inf;self.progress=None
    def local_position(self,odom,yaw):
        if odom!=self.previous_odom:
            old=self.previous_odom;dx,dy=odom[0]-old[0],odom[1]-old[1]
            wheel_heading=old[2]+.5*wrap(odom[2]-old[2])
            imu_heading=self.previous_imu_yaw+.5*wrap(yaw-self.previous_imu_yaw)
            # Wheel positions already contain wheel-derived yaw. Rotate each
            # increment using the measured IMU yaw, rather than allowing yaw
            # drift during a turn to bend the local waypoint coordinates.
            cs,sn=math.cos(imu_heading-wheel_heading),math.sin(imu_heading-wheel_heading)
            ax,ay=self.axle_position;self.axle_position=(ax+cs*dx-sn*dy,ay+sn*dx+cs*dy)
            self.previous_odom=odom;self.previous_imu_yaw=yaw
        return (self.axle_position[0]+.051*(math.cos(yaw)-math.cos(self.yaw0)),
                self.axle_position[1]+.051*(math.sin(yaw)-math.sin(self.yaw0)))
    def step(self,odom,yaw,gyro,now):
        self.position=self.local_position(odom,yaw)
        if self.index>=len(self.points):return 0.,0.,True
        x,y,reverse=self.points[self.index];dx,dy=x-self.position[0],y-self.position[1];distance=math.hypot(dx,dy)
        tolerance=.012 if self.index<2 else .025
        if distance<tolerance:
            self.index+=1;self.turning=True;self.best=math.inf;self.progress=now;return 0.,0.,self.index==len(self.points)
        if distance<self.best-.008:self.best=distance;self.progress=now
        if self.progress is None:self.progress=now
        if now-self.progress>18:raise RuntimeError('Tidak ada kemajuan waypoint bantuan celah')
        error=wrap(math.atan2(dy,dx)+(math.pi if reverse else 0.)-yaw)
        if self.turning:
            # Once aligned, brake and let angular velocity settle. Continuing
            # the minimum turn command while waiting for the gyro to slow
            # causes repeated left/right pulses around the same heading.
            if abs(error)<.055:
                if abs(gyro)<.08:self.turning=False
                return 0.,0.,False
            return 0.,math.copysign(clamp(1.8*abs(error),.14,.55),error),False
        if abs(error)>.45:self.turning=True;return 0.,clamp(2*error,-.55,.55),False
        speed=min(.035 if reverse else .065,max(.015,.8*distance))*math.cos(error)**2
        return (-speed if reverse else speed),clamp(2.4*error-.12*gyro,-.45,.45),False

class GreenPhotoTransfer(GapAssist):
    """Continuous forward transfer around blue to a green-photo stand-off."""
    def __init__(self,odom,yaw,blue,green,initial_heading,side=1):
        super().__init__(odom,yaw,(0.,0.),initial_heading)
        cs,sn=math.cos(yaw),math.sin(yaw)
        bx,by=cs*blue[0]-sn*blue[1],sn*blue[0]+cs*blue[1]
        gx,gy=cs*green[0]-sn*green[1],sn*green[0]+cs*green[1]
        fx,fy=math.cos(initial_heading),math.sin(initial_heading)
        lx,ly=-side*fy,side*fx
        # First remain on the outside of blue, then approach green at the
        # same bearing used for the photo. No look-back to blue is necessary.
        self.points=[(bx+.30*lx-.12*fx,by+.30*ly-.12*fy,False),
                     (gx+.45*lx+.15*fx,gy+.45*ly+.15*fy,False)]
        self.turning=False;self.starts=[(0.,0.),self.points[0][:2]]
    def step(self,odom,yaw,gyro,now):
        self.position=self.local_position(odom,yaw)
        if self.index>=2:return 0.,0.,True
        px,py=self.position;end=self.points[self.index];sx,sy=self.starts[self.index]
        ux,uy=end[0]-sx,end[1]-sy;length=math.hypot(ux,uy)
        if length<.001:raise RuntimeError('Geometri perpindahan foto tidak valid')
        ux,uy=ux/length,uy/length;along=clamp((px-sx)*ux+(py-sy)*uy,0.,length)
        if self.index==0 and (math.hypot(end[0]-px,end[1]-py)<.06 or along>=length):
            self.index=1;end=self.points[1];sx,sy=self.starts[1]
            ux,uy=end[0]-sx,end[1]-sy;length=math.hypot(ux,uy)
            if length<.001:raise RuntimeError('Titik foto hijau tidak valid')
            ux,uy=ux/length,uy/length;along=clamp((px-sx)*ux+(py-sy)*uy,0.,length)
        distance=math.hypot(self.points[1][0]-px,self.points[1][1]-py)
        if self.index==1 and distance<.025:self.index=2;return 0.,0.,True
        remaining=length-along+(math.dist(self.points[0][:2],self.points[1][:2]) if self.index==0 else 0.)
        if remaining<self.best-.008:self.best=remaining;self.progress=now
        if self.progress is None:self.progress=now
        if now-self.progress>18:raise RuntimeError('Tidak ada kemajuan menuju foto box hijau')
        lookahead=.12;travel=min(lookahead,length-along)
        tx,ty=sx+(along+travel)*ux,sy+(along+travel)*uy
        if self.index==0 and travel<lookahead:
            vx,vy=self.points[1][0]-end[0],self.points[1][1]-end[1];span=math.hypot(vx,vy)
            extra=min(lookahead-travel,span)
            if span>.001:tx,ty=end[0]+extra*vx/span,end[1]+extra*vy/span
        error=wrap(math.atan2(ty-py,tx-px)-yaw)
        w=clamp(2.2*error-.18*gyro,-.55,.55)
        speed=min(.045,max(.012,.8*distance))*math.cos(error)**2 if abs(error)<.85 else 0.
        return speed,w,False
