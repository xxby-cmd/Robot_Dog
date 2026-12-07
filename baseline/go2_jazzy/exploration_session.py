"""Bounded frontier mission on the existing NavigationSession, never a drive source."""
from concurrent.futures import ThreadPoolExecutor
import math
import time
from exploration_core import positive, search_frontiers, known_area, known_navigation_cost, map_signature
from navigation_core import validate_goal, fresh_timestamp


class ExplorationSession:
    def __init__(self,navigation,snapshot):
        self.nav=navigation;self.snapshot=snapshot
        self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='frontier-map')
        self.future=None;self.epoch=0;self.active=False;self.phase='idle';self.closed=False
        self.text='先开始建图，再开始自动探索；手动控制随时接管。'
        self.candidates=[];self.target=None;self.completed=0;self.failed=0
        self.initial_area=None;self.area=0.;self.events=[];self.excluded=[]
        self.radius=6.;self.seconds=600.;self.center=None;self.started=0.;self.manual_revision=None

    def event(self,kind,**values):
        self.events.append({'wall':time.monotonic(),'kind':kind,**values});self.events[:]=self.events[-1000:]

    def start(self,radius=6.,minutes=10.):
        if self.closed or self.active:return False
        try:
            radius=positive(radius);seconds=positive(positive(minutes)*60)
            grid,pose=self.snapshot()
            if not all(math.isfinite(v) for v in pose):raise ValueError('当前位置无效')
            if not self.nav.router or 'manual_revision' not in self.nav.router:
                raise ValueError('请先应用工程更新，等待新的控制服务就绪')
            if not self.nav.router.get('motion_healthy'):raise ValueError('机器狗尚未站稳或控制器未就绪')
            if self.nav.phase in ('planning','reserving','draining','accepting','activating','moving') or self.nav.result_pending or self.nav.generation is not None or self.nav.pending_goals or self.nav.pending_arms or self.nav.pending_results or self.nav.barrier:
                raise ValueError('请先结束当前导航任务，再开始探索')
        except (ValueError,RuntimeError) as error:self.text=str(error);return False
        self.epoch+=1;self.active=True;self.phase='starting'
        self.radius=radius;self.seconds=seconds;self.center=pose[:2];self.started=time.monotonic()
        self.manual_revision=self.nav.router['manual_revision'];self.completed=0;self.failed=0
        self.initial_area=None;self.area=0.;self.excluded=[self.center];self.candidates=[];self.target=None;self.events=[]
        self.nav.path_validator=lambda path:all(math.hypot(p.pose.position.x-self.center[0],p.pose.position.y-self.center[1])<=max(0.,self.radius-.60) for p in path.poses)
        self.nav.start();self.text='正在等待建图与导航就绪……';self.event('start',center=self.center,radius=radius,seconds=seconds)
        return True

    def stop(self,text='探索已停止；需点击开始才会继续。',cancel=True,phase='stopped'):
        if not self.active:return
        self.active=False;self.phase=phase;self.text=text;self.epoch+=1
        self.nav.path_validator=None
        if self.future is not None:self.future.cancel();self.future=None
        if cancel:self.nav.cancel(text)
        self.event('stop',reason=text,completed=self.completed)

    def idle_navigation(self):
        return not (self.nav.generation is not None or self.nav.result_pending or self.nav.pending_goals or self.nav.pending_arms or self.nav.pending_results or self.nav.barrier)

    @staticmethod
    def analyze(grid,pose,center,radius,excluded,costmap):
        result=search_frontiers(grid,pose,center,radius,excluded,costmap=costmap)
        result['area']=known_area(grid,center,radius)
        result['map_signature']=map_signature(grid)
        result['costmap_signature']=map_signature(costmap)
        return result

    def poll(self):
        if not self.active:return
        now=time.monotonic();state=self.nav.router or {}
        if now-self.started>=self.seconds:
            self.stop('本轮时长已到，已停止；地图可以保存。',phase='finished');return
        if now-self.nav.router_received>2 or not state.get('motion_healthy'):
            self.stop('控制反馈或姿态失效，探索已停止。');return
        if state.get('manual_revision')!=self.manual_revision:
            # This remains observable between navigation leases and after a release.
            self.stop('手动控制已接管，自动探索保持停止。',cancel=False);return
        try:grid,pose=self.snapshot()
        except (RuntimeError,ValueError) as error:
            self.stop('建图或定位失效，探索已停止：'+str(error));return
        if math.hypot(pose[0]-self.center[0],pose[1]-self.center[1])>max(0.,self.radius-.60):
            self.stop('估计位置到达本轮范围边缘，探索已停止。');return
        if self.phase=='starting':
            if self.nav.ready() and state.get('navigation_healthy') and self.nav.costmap_fresh():
                self.phase='selecting';self.text='正在寻找可达的探索边界……'
            elif self.nav.phase=='error' or now-self.started>100:
                self.stop('导航未就绪，探索已停止；请查看导航状态。')
            return
        if not self.nav.ready() or not state.get('navigation_healthy'):
            self.stop('导航或传感器失效，探索已停止。');return
        costmap=self.nav.global_costmap
        if not self.nav.costmap_fresh():
            self.stop('导航代价地图未更新，探索已停止。');return
        if self.phase=='navigating':
            if self.nav.phase=='arrived':
                self.completed+=1;self.failed=0;self.excluded.append(pose[:2]);self.phase='settling'
                self.settled_at=now;self.arrival_clock=state.get('clock_seconds')
                self.arrival_map=id(grid);self.event('arrived',target=self.target,pose=pose)
                self.text=f'已到达 {self.completed} 个探索点，等待新地图……'
            elif self.nav.phase=='error' and self.nav.failure_kind=='planning':
                self.failed+=1;self.excluded.append(self.target[:2]);self.phase='selecting'
                self.event('unreachable',target=self.target,reason=self.nav.text)
                if self.failed>=5:self.stop('连续边界不可达，已停车；请检查地图后重新开始。')
            elif self.nav.phase in ('error','cancelled','offline'):
                self.stop('导航已中断，探索保持停止：'+self.nav.text,cancel=False)
            else:self.text=f'探索中 · 已到达 {self.completed} 个点 · '+self.nav.text
            return
        if self.phase=='settling':
            if id(grid)==self.arrival_map and not fresh_timestamp(self.arrival_clock,state.get('clock_seconds'),3.):
                self.stop('到点后地图未更新，已停止探索。');return
            if now-self.settled_at<3 or id(grid)==self.arrival_map:return
            self.phase='selecting'
        if self.phase=='selecting':
            if not self.idle_navigation():return
            if self.future is None:
                self.analysis_epoch=self.epoch;self.analysis_pose=pose
                self.future=self.pool.submit(self.analyze,grid,pose,self.center,self.radius,tuple(self.excluded),costmap);return
            if not self.future.done():return
            future=self.future;self.future=None
            if self.analysis_epoch!=self.epoch:return
            try:result=future.result()
            except Exception as error:self.stop('边界分析未完成，已停止：'+str(error));return
            if math.hypot(pose[0]-self.analysis_pose[0],pose[1]-self.analysis_pose[1])>.3:return
            if not result['goals'] and (result['map_signature']!=map_signature(grid) or result['costmap_signature']!=map_signature(costmap)):
                self.text='地图已更新，重新检查探索边界……';return
            self.candidates=result['goals'];self.area=result['area']
            if self.initial_area is None:self.initial_area=self.area
            self.event('frontiers',count=result['frontiers'],candidates=self.candidates,known_area_m2=self.area)
            if not self.candidates:
                if result.get('bootstrap_needed'):
                    self.stop('周围已知空地不足，已停车；请先手动缓慢行走补图，或在保存位置附近加载地图。',cancel=False)
                    return
                self.stop(result['reason']+'；已停车，可保存地图。',cancel=False,phase='blocked' if result.get('unreachable_remaining') else 'finished');return
            target=self.candidates[0]['target']
            try:validate_goal(*target,grid)
            except ValueError:return
            if not known_navigation_cost(costmap,*target[:2]):return
            if self.nav.send(target):
                self.target=target;self.phase='navigating';self.event('goal',target=target,known_area_m2=self.area)
                self.text=f'自动前往探索点 {self.completed+1}……'
            else:self.stop('探索目标未发送：'+self.nav.text)

    def close(self):
        self.stop('正在关闭探索……');self.closed=True
        self.pool.shutdown(wait=False,cancel_futures=True)
