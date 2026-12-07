"""Navigation coordinates and command ownership; independent of ROS and Gazebo."""
import math

ZERO = (0.,0.,0.,0.,0.,0.)
SELF_X = .50
SELF_Y = .32


def fresh_timestamp(stamp, now, maximum_age):
    """Compare timestamps in one clock domain; allow only small future skew."""
    if stamp is None or now is None:
        return False
    if not all(math.isfinite(v) for v in (stamp, now, maximum_age)) or maximum_age <= 0:
        return False
    return -.2 <= now-stamp <= maximum_age


def finite_velocity(values):
    return len(values)==6 and all(math.isfinite(v) for v in values)


def bound_navigation(values,linear_limit,angular_limit):
    """Enforce the configured planar Nav2 reference at the sole drive output.

    RPP's acceleration rule can emit a turn above its nominal rotation setting
    when measured angular velocity is already high. Manual input never uses this.
    """
    if not all(math.isfinite(v) and v>0 for v in (linear_limit,angular_limit)):
        raise ValueError('自动导航速度配置必须是正有限数值')
    if not finite_velocity(values):return ZERO
    # Uniform time scaling preserves the collision-checked v/omega curvature.
    scale=min(1.,linear_limit/abs(values[0]) if values[0] else 1.,
              angular_limit/abs(values[5]) if values[5] else 1.)
    return (values[0]*scale,0.,0.,0.,0.,values[5]*scale)


def map_yaw(info):
    q=info.origin.orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def world_to_cell(x,y,info):
    if not all(math.isfinite(v) for v in (x,y,info.resolution)) or info.resolution<=0:
        raise ValueError('目标坐标或地图分辨率无效')
    yaw=map_yaw(info)
    dx,dy=x-info.origin.position.x,y-info.origin.position.y
    col=math.floor((math.cos(yaw)*dx+math.sin(yaw)*dy)/info.resolution)
    row=math.floor((-math.sin(yaw)*dx+math.cos(yaw)*dy)/info.resolution)
    if not (0<=col<info.width and 0<=row<info.height):
        raise ValueError('目标在地图范围之外')
    return col,row


def pixel_goal(x,y,width,height,info):
    scale=min(width/info.width,height/info.height)
    ox,oy=(width-info.width*scale)/2,(height-info.height*scale)/2
    u,v=(x-ox)/scale,info.height-(y-oy)/scale
    if not (0<=u<info.width and 0<=v<info.height):
        raise ValueError('请在地图内部选择目标')
    yaw=map_yaw(info)
    a,b=u*info.resolution,v*info.resolution
    return (info.origin.position.x+math.cos(yaw)*a-math.sin(yaw)*b,
            info.origin.position.y+math.sin(yaw)*a+math.cos(yaw)*b)


def world_pixel(x,y,width,height,info):
    scale=min(width/info.width,height/info.height)
    yaw=map_yaw(info)
    dx,dy=x-info.origin.position.x,y-info.origin.position.y
    u=(math.cos(yaw)*dx+math.sin(yaw)*dy)/info.resolution
    v=(-math.sin(yaw)*dx+math.cos(yaw)*dy)/info.resolution
    return ((width-info.width*scale)/2+u*scale,
            (height-info.height*scale)/2+(info.height-v)*scale)


def validate_goal(x,y,theta,grid):
    if not math.isfinite(theta):
        raise ValueError('目标朝向必须是有限数字')
    col,row=world_to_cell(x,y,grid.info)
    value=grid.data[row*grid.info.width+col]
    if value<0:
        raise ValueError('目标尚未被建图观测，请先补充地图')
    if value>=50:
        raise ValueError('目标位于障碍物，请选择空地')
    return x,y,math.atan2(math.sin(theta),math.cos(theta))


def clear_goal(grid,x,y,radius=.65):
    info=grid.info
    try:world_to_cell(x,y,info)
    except ValueError:return False
    angle=map_yaw(info);c,s=math.cos(angle),math.sin(angle)
    dx,dy=x-info.origin.position.x,y-info.origin.position.y
    a,b=c*dx+s*dy,-s*dx+c*dy;res=info.resolution
    left,right=math.floor((a-radius)/res),math.floor((a+radius)/res)
    bottom,top=math.floor((b-radius)/res),math.floor((b+radius)/res)
    if left<0 or bottom<0 or right>=info.width or top>=info.height:return False
    data=grid.data
    for row in range(bottom,top+1):
        for col in range(left,right+1):
            # Circle / cell-AABB intersection, at the actual continuous pose.
            # A cell-center approximation misses corners after subcell motion.
            ex=max(col*res-a,0.,a-(col+1)*res)
            ey=max(row*res-b,0.,b-(row+1)*res)
            if ex*ex+ey*ey<=radius*radius:
                v=data[row*info.width+col]
                if v<0 or v>=50:return False
    return True


def remaining_path_known(grid,points,position=None):
    """Check the remaining centerline, including cells crossed between samples."""
    if not points:return True
    if position is not None:
        nearest=min(range(len(points)),key=lambda i:math.dist(points[i],position))
        points=[position]+points[nearest:]
    resolution=grid.info.resolution
    if not math.isfinite(resolution) or resolution<=0:return False
    for a,b in zip(points,points[1:] or points):
        count=max(1,math.ceil(math.dist(a,b)/(resolution/2)))
        for step in range(count+1):
            x=a[0]+(b[0]-a[0])*step/count;y=a[1]+(b[1]-a[1])*step/count
            # A radius of half the sample spacing covers every intervening
            # centerline point, including subcell/corner intersections.
            if not clear_goal(grid,x,y,radius=resolution/4):return False
    return True


class CommandAuthority:
    """Manual commands revoke navigation; stale navigation never resumes itself."""
    def __init__(self):
        self.mode='manual'
        self.generation=0
        self.manual_revision=0
        self.reason='等待控制指令'
        self.manual_time=-math.inf
        self.nav_time=None
        self.arm_time=None
        self.manual_values=ZERO
        self.nav_values=ZERO
        self.owner=''
        self.lease_time=None
        self.minimum_stamp=None
        self.source_stamp=None
        self.clock_stamp=None
        self.clock_seen=None
        self.clock_in_gap=False
        self.clock_gap_stamp=None
        self.clock_gap_started=None
        self.clock_recovered=None
        self.clock_gap_consumed=False
        self.resume_time=None

    def manual(self,values,now):
        self.manual_revision+=1
        self.generation+=1
        self.mode='manual'
        self.reason='手动控制或停止'
        self.manual_time=now
        self.manual_values=tuple(values) if finite_velocity(values) else ZERO
        self.nav_time=None
        self.nav_values=ZERO
        self.owner=''

    def disable(self,reason):
        self.generation+=1
        self.mode='stopped'
        self.reason=reason
        self.nav_time=None
        self.nav_values=ZERO
        self.manual_values=ZERO
        self.owner=''

    def arm(self,now,healthy,owner,expected_generation):
        if not owner or expected_generation!=self.generation:
            return False,'控制状态已变化，请重新发送目标'
        if not healthy:
            return False,'定位、传感器或姿态尚未就绪'
        if self.mode in ('reserved','navigation','paused'):
            return False,'已有导航任务，请先取消'
        if now-self.manual_time<.35:
            return False,'手动停止正在完成，请稍后重试'
        self.generation+=1
        self.mode='reserved'
        self.reason='等待本次导航指令'
        self.arm_time=now
        self.nav_time=None
        self.nav_values=ZERO
        self.owner=owner
        self.lease_time=now
        self.source_stamp=None;self.resume_time=None
        return True,'导航已接管'

    def heartbeat(self,owner,generation,now):
        if self.mode in ('reserved','navigation','paused') and self.owner==owner and self.generation==generation:
            self.lease_time=now

    def activate(self,owner,generation,now,stamp):
        if self.mode!='reserved' or self.owner!=owner or self.generation!=generation:
            return False
        self.mode='navigation'
        self.minimum_stamp=stamp
        self.arm_time=now
        self.nav_time=None
        self.nav_values=ZERO
        return True

    def release(self,owner,generation):
        if self.mode not in ('reserved','navigation','paused') or self.owner!=owner or self.generation!=generation:
            return False
        self.disable('导航已取消或结束')
        return True

    def observe_clock(self,stamp,now):
        if not math.isfinite(stamp):return
        if self.clock_stamp is not None:
            if stamp<self.clock_stamp:
                self.disable('仿真时钟重置，已停止')
                self.clock_gap_stamp=None;self.clock_gap_started=None;self.clock_recovered=None;self.clock_in_gap=False;self.clock_gap_consumed=True
            elif stamp==self.clock_stamp:return
            else:
                gap=now-self.clock_seen
                # A late tick must not wash an already expired clock into health.
                if gap>=2 and self.mode in ('reserved','navigation','paused'):
                    self.disable('仿真时钟中断，导航已停止')
                if gap>.25:
                    if not self.clock_in_gap:
                        self.clock_gap_stamp=self.clock_stamp
                        self.clock_gap_started=self.clock_seen
                        self.clock_gap_consumed=False
                    self.clock_recovered=now
                    if self.mode=='paused':self.resume_time=now
                self.clock_in_gap=False
        self.clock_stamp=stamp;self.clock_seen=now

    def clock_stalled(self,now):
        stalled=self.clock_seen is not None and now-self.clock_seen>.25
        if stalled and not self.clock_in_gap:
            self.clock_gap_stamp=self.clock_stamp;self.clock_gap_started=self.clock_seen
            self.clock_recovered=None;self.clock_gap_consumed=False;self.clock_in_gap=True
        return stalled

    def navigation(self,values,now,stamp,healthy=True):
        if self.mode not in ('navigation','paused'):return
        if not healthy or now-self.lease_time>1 or (self.clock_seen is not None and now-self.clock_seen>=2):
            self.disable('导航数据或控制会话失效，已停止');return
        if self.mode=='paused' and self.resume_time is not None and now-self.resume_time>.75:
            self.disable('仿真恢复后未收到新导航帧，已停止');return
        if not math.isfinite(stamp) or stamp<=self.minimum_stamp:return
        if self.mode=='paused' and (self.clock_stamp is None or self.clock_stamp<=self.minimum_stamp):return
        if self.source_stamp is not None and stamp<=self.source_stamp:
            # Retransmitting the same simulated instant is not a fresh frame.
            # A stop remains safe to apply, without renewing the watchdog.
            if finite_velocity(values) and not any(values):self.nav_values=ZERO
            return
        if not finite_velocity(values):
            self.disable('导航指令无效，已停止');return
        was_paused=self.mode=='paused'
        self.nav_time=now;self.nav_values=tuple(values)
        self.source_stamp=max(stamp,self.source_stamp if self.source_stamp is not None else stamp)
        self.mode='navigation';self.resume_time=None
        if was_paused:self.reason='仿真已恢复，使用新帧继续本次导航'

    def output(self,now,healthy=True,nav_healthy=True):
        if not healthy:
            if self.mode in ('reserved','navigation','paused'):
                self.disable('关节或姿态失效，导航已停止')
            return ZERO
        if self.mode in ('reserved','navigation','paused'):
            if now-self.lease_time>1.0:
                self.disable('导航控制会话中断，已停止')
                return ZERO
            if not nav_healthy:
                self.disable('定位或导航传感器失效，已停止')
                return ZERO
            stalled=self.clock_stalled(now)
            if self.clock_seen is not None and now-self.clock_seen>=2:
                self.disable('仿真时钟中断，导航已停止');return ZERO
            if self.mode=='reserved':return ZERO
            if self.mode=='paused':
                if stalled:self.resume_time=None
                elif self.resume_time is None:self.resume_time=now
                if self.resume_time is not None and now-self.resume_time>.75:
                    self.disable('仿真恢复后未收到新导航帧，已停止')
                return ZERO
            if self.nav_time is None:
                if now-self.arm_time>6:
                    self.disable('未收到本次导航指令，已停止')
                return ZERO
            if now-self.nav_time>.75:
                # Stop at the same wall deadline. A proven short clock pause only
                # retains intent; it never retains output or renews old commands.
                overlaps=(self.clock_gap_started is not None and self.clock_gap_started-self.nav_time<=.75)
                recent=(self.clock_recovered is not None and now-self.clock_recovered<=.75 and self.nav_time<=self.clock_recovered)
                if not self.clock_gap_consumed and overlaps and (stalled or recent):
                    self.clock_gap_consumed=True;self.mode='paused'
                    self.minimum_stamp=max(self.minimum_stamp,self.source_stamp or self.minimum_stamp,self.clock_gap_stamp)
                    self.nav_values=ZERO;self.nav_time=None
                    self.resume_time=None if stalled else self.clock_recovered
                    self.reason='仿真短暂停顿，已停车等待新帧'
                else:self.disable('导航指令中断，已停止')
                return ZERO
            return self.nav_values
        if self.mode=='manual' and now-self.manual_time<=.5:
            return self.manual_values
        return ZERO
