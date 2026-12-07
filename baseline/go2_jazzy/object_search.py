"""One bounded classroom search; delegates all motion to existing exploration."""
from collections import OrderedDict
import math
import time
import numpy as np
import rclpy
from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection2DArray
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformException
from sensor_measurements import depth_array,body_points
from object_search_core import Confirmation,LABELS,measured_box_point
from exploration_core import positive

def key(m):
    return (m.header.stamp.sec,m.header.stamp.nanosec,m.header.frame_id)

class ObjectSearch:
    def __init__(self,node,buffer,explorer,snapshot,detector_ready):
        self.node=node;self.buffer=buffer;self.explorer=explorer;self.snapshot=snapshot
        self.detector_ready=detector_ready;self.depth=OrderedDict();self.detections=OrderedDict();self.info=None
        self.active=False;self.phase='idle';self.text='选择普通物品，开始寻找。';self.result=None
        self.confirm=Confirmation();self.events=[];self.owned=False
        self.subscriptions=[
            node.create_subscription(Image,'/d455/depth_image',self.remember_depth,qos_profile_sensor_data),
            node.create_subscription(CameraInfo,'/d455/camera_info',lambda m:setattr(self,'info',m),qos_profile_sensor_data),
            node.create_subscription(Detection2DArray,'/yolo/detections',self.remember_detection,qos_profile_sensor_data)]
    def remember_depth(self,m):
        self.depth[key(m)]=(m,time.monotonic())
        while len(self.depth)>16:self.depth.popitem(last=False)
    def remember_detection(self,m):
        self.detections[key(m)]=(m,time.monotonic())
        while len(self.detections)>8:self.detections.popitem(last=False)
    def event(self,kind,**kwargs):
        self.events.append({'kind':kind,'wall':time.monotonic(),**kwargs})
    def start(self,label,radius,minutes):
        if self.active or self.explorer.active:return False
        try:
            if label not in LABELS:raise ValueError('请选择椅子或瓶子')
            self.radius=positive(radius);self.seconds=positive(positive(minutes)*60)
            _,pose=self.snapshot()
            state=self.explorer.nav.router or {}
            if not state.get('motion_healthy') or 'manual_revision' not in state or not self.explorer.idle_navigation() or self.explorer.nav.phase in ('planning','reserving','draining','accepting','activating','moving'):
                raise ValueError('请先停止其它任务并等待行走就绪')
        except (ValueError,RuntimeError) as e:self.text=str(e);return False
        self.active=True;self.phase='waiting';self.label=label;self.started=time.monotonic();self.last_pair=0.;self.first_pair=0.
        self.manual_revision=state['manual_revision'];self.confirm.reset();self.result=None;self.owned=False;self.events=[]
        self.detections.clear();self.text='正在等待新鲜目标检测和深度图……'
        self.event('start',label=label);return True
    def stop(self,text='寻找已停止。',phase='stopped',cancel=True):
        if not self.active:return
        self.active=False;self.phase=phase;self.text=text
        if self.owned and self.explorer.active:self.explorer.stop(text,cancel=cancel)
        self.owned=False;self.event('stop',reason=text,phase=phase)
    def observe(self,now):
        if self.info is None:return
        for stamp,(msg,received) in list(self.detections.items()):
            if now-received>3:self.detections.pop(stamp,None);continue
            if stamp not in self.depth:continue
            d,at=self.depth[stamp]
            if at<self.started or received<self.started or now-at>3:
                self.detections.pop(stamp,None);continue
            if (d.width,d.height)!=(self.info.width,self.info.height) or d.header.frame_id!=self.info.header.frame_id:continue
            if np.any(np.abs(np.asarray(self.info.d))>1e-8):continue
            robot_now=self.node.get_clock().now().nanoseconds/1e9
            if not -.2<=robot_now-(stamp[0]+stamp[1]/1e9)<=3:
                self.detections.pop(stamp,None);continue
            try:tf=self.buffer.lookup_transform('map',d.header.frame_id,rclpy.time.Time.from_msg(d.header.stamp))
            except TransformException:continue
            self.detections.pop(stamp,None);self.last_pair=now
            if not self.first_pair:self.first_pair=now
            best=None
            for item in msg.detections:
                hyps=sorted((r.hypothesis for r in item.results),key=lambda h:h.score,reverse=True)
                if not hyps or hyps[0].class_id!=LABELS[self.label] or hyps[0].score<.35:continue
                b=item.bbox
                try:
                    optical=measured_box_point(depth_array(d),self.info.k,(b.center.position.x,b.center.position.y,b.size_x,b.size_y))
                except (ValueError,np.linalg.LinAlgError):continue
                if optical is None:continue
                point=body_points([optical],tf.transform)[0]
                if best is None or hyps[0].score>best[0]:best=(hyps[0].score,point)
            point=self.confirm.accept(stamp,best[1] if best else None,best[0] if best else 0.,now)
            if point is not None:
                _,pose=self.snapshot()
                distance=math.hypot(point[0]-pose[0],point[1]-pose[1])
                self.result={'label':self.label,'map_xyz':list(point),'planar_distance_m':distance,'stamp':list(stamp),'confirmed_frames':self.confirm.count}
                self.event('confirmed',**self.result)
                self.stop(f'找到{self.label}，估计距离 {distance:.2f} 米；已停止寻找。',phase='found')
                return
    def poll(self):
        if not self.active:return
        now=time.monotonic();nav=self.explorer.nav;state=nav.router or {}
        if now-self.started>=self.seconds:self.stop('本轮时长已到，尚未确认目标。',phase='not_found');return
        if now-nav.router_received>2 or not state.get('motion_healthy'):
            self.stop('控制反馈失效，寻找已停止。');return
        if state.get('manual_revision')!=self.manual_revision:
            self.stop('手动接管，寻找已停止。',cancel=False);return
        try:self.snapshot()
        except (ValueError,RuntimeError) as e:self.stop('定位或地图失效：'+str(e));return
        if not self.detector_ready():self.stop('识别未运行，寻找已停止。');return
        try:self.observe(now)
        except (ValueError,RuntimeError) as e:self.stop('观测未就绪：'+str(e));return
        if not self.active:return
        if self.owned:
            if now-self.last_pair>4:self.stop('检测或深度反馈中断，已停车。');return
            self.explorer.poll()
            if not self.explorer.active:
                self.stop('本轮未确认目标：'+self.explorer.text,phase='not_found',cancel=False)
            else:self.text='寻找'+self.label+' · '+self.explorer.text
        elif self.last_pair:
            # Initial stationary window protects a visible object from being
            # lost by starting a frontier route on the first empty frame.
            self.confirm.prune(now)
            if now-self.first_pair<4 or (self.confirm.samples and now-self.first_pair<10):
                self.text='正在原地核对'+self.label+'的多帧观测……';return
            if self.explorer.start(self.radius,max(.01,(self.seconds-(now-self.started))/60)):
                self.owned=True;self.phase='exploring';self.event('exploration_started')
            else:self.stop('探索未开始：'+self.explorer.text)
        elif now-self.started>35:self.stop('等待有效检测/深度超时，未开始移动。')
