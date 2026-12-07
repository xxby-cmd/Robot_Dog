"""Nonblocking Nav2 actions and a two-phase, generation-bound drive lease."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose, FollowPath
from nav_msgs.msg import Path as Route
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from robotdog_navigation_interfaces.srv import NavigationControl
from navigation_core import validate_goal, remaining_path_known, fresh_timestamp


class NavigationSession:
    def __init__(self,node):
        self.node=node
        self.process=None;self.owner_file=None;self.process_owned=False
        self.plan_client=ActionClient(node,ComputePathToPose,'/compute_path_to_pose')
        self.goal_client=ActionClient(node,NavigateToPose,'/navigate_to_pose')
        self.control=node.create_client(NavigationControl,'/robotdog/navigation/control')
        # Drain only goals accepted before the reservation, while drive is held at zero.
        self.actions={name:(node.create_client(CancelGoal,name+'/_action/cancel_goal'),
                           node.create_client(kind.Impl.GetResultService,name+'/_action/get_result'),kind)
                      for name,kind in [('/navigate_to_pose',NavigateToPose),('/follow_path',FollowPath)]}
        self.stop_pub=node.create_publisher(Twist,'/cmd_vel',10)
        self.heartbeat_pub=node.create_publisher(String,'/robotdog/navigation/heartbeat',10)
        self.last_heartbeat=0.
        self.states={name:node.create_client(GetState,'/'+name+'/get_state') for name in
                     ('planner_server','controller_server','collision_monitor','bt_navigator')}
        self.lifecycle={};self.lifecycle_received={};self.state_futures={};self.state_requested={};self.last_query=0.
        self.router=None;self.router_received=0.
        self.text='先开始建图，取得地图和位置后启动导航服务。'
        self.phase='offline';self.path=None;self.target=None
        self.grid=None;self.current_pose=None
        self.global_costmap=None;self.costmap_received=0.
        self.owner='';self.generation=None;self.intent_generation=None
        self.epoch=0;self.handle=None;self.plan_handle=None
        self.pending_arms=set();self.pending_goals=set();self.pending_results=set()
        self.barrier=set();self.barrier_stamp=None;self.phase_started=0.
        self.cancelled_at=None;self.result_pending=False
        self.distance=None;self.closed=False;self.started_at=None
        self.result_code=None;self.last_plan_size=0
        self.failure_kind='';self.path_validator=None
        node.create_subscription(String,'/robotdog/control_state',self.router_state,
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(Route,'/plan',self.route,10)
        node.create_subscription(OccupancyGrid,'/map',self.map_updated,
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(OccupancyGrid,'/global_costmap/costmap',self.costmap_updated,
                                 QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def costmap_updated(self,data):
        if data.header.frame_id!='map':
            self.global_costmap=None;return
        self.global_costmap=data;self.costmap_received=time.monotonic()

    def costmap_fresh(self):
        if self.global_costmap is None:return False
        stamp=self.global_costmap.header.stamp
        # Nav2 publishes this map in simulation time. Host speed must not turn
        # one healthy simulation second into an expired map. The router keeps
        # its independent wall-clock/lease/source watchdogs unchanged.
        return fresh_timestamp(stamp.sec+stamp.nanosec/1e9,
                               self.node.get_clock().now().nanoseconds/1e9,1.5)

    def map_updated(self,data):
        self.grid=data
        # A retained final-approach path must never keep an invalid target alive.
        if self.phase not in ('planning','reserving','draining','accepting','activating','moving') or self.target is None:return
        try:
            if data.header.frame_id!='map':raise ValueError('地图坐标系无效')
            validate_goal(*self.target,data)
            if self.path is not None:
                points=[(p.pose.position.x,p.pose.position.y) for p in self.path.poses]
                if not remaining_path_known(data,points,self.current_pose):
                    raise ValueError('剩余路径已变为未知或占据')
        except ValueError:self.fail('目标所在地图区域已变化，导航已停止，请重新选点。')

    def route(self,data):
        if self.valid_path(data):
            if self.path_validator is not None and self.phase in ('accepting','activating','moving') and not self.path_validator(data):
                self.fail('执行路线超出本轮探索范围，已停止。');return
            if self.grid is not None and self.phase in ('accepting','activating','moving'):
                points=[(p.pose.position.x,p.pose.position.y) for p in data.poses]
                if not remaining_path_known(self.grid,points,self.current_pose):
                    self.fail('执行路径已变为未知或占据，导航已停止。');return
            self.path=data

    @staticmethod
    def valid_path(data):
        return data.header.frame_id=='map' and bool(data.poses) and all(
            math.isfinite(v) for pose in data.poses for v in (pose.pose.position.x,pose.pose.position.y))

    @staticmethod
    def response(future):
        # rclpy cancelled futures return None, rather than raising CancelledError.
        if future.cancelled():return None
        return future.result()

    def router_state(self,data):
        try:item=json.loads(data.data)
        except (TypeError,ValueError):return
        if not isinstance(item,dict):return
        self.router=item;self.router_received=time.monotonic()
        if self.phase in ('planning','reserving','draining','accepting','activating','moving'):
            owned=item.get('mode') in ('reserved','navigation','paused') and item.get('owner')==self.owner
            if self.intent_generation is not None and item.get('generation',0)>self.intent_generation and not owned:
                self.cancel('导航已停止：'+item.get('reason','控制权已更改'),release=False,override=False)

    def active(self):
        now=time.monotonic()
        return all(self.lifecycle.get(name)==3 and now-self.lifecycle_received.get(name,0)<4 for name in self.states)

    def ready(self):
        return (self.active() and self.plan_client.server_is_ready() and self.goal_client.server_is_ready()
                and self.control.service_is_ready() and all(c.service_is_ready() and r.service_is_ready()
                     for c,r,_ in self.actions.values()) and self.router is not None
                and time.monotonic()-self.router_received<2)

    def start(self):
        if self.closed:return
        if self.ready():
            if self.phase in ('offline','error','starting'):self.phase='ready'
            self.text='导航服务就绪；选择空地，发送目标。';return
        if self.process is not None and self.process.poll() is None:return
        self.phase='starting';self.text='正在启动规划、路径跟踪和避障服务……'
        self.started_at=time.monotonic()
        path=Path.home()/'.ros/navigation.log';path.parent.mkdir(exist_ok=True)
        self.owner_file=Path.home()/'.cache'/('robotdog-navigation-owner-'+uuid.uuid4().hex)
        self.process_owned=False
        environment=dict(os.environ,ROBOTDOG_NAVIGATION_OWNER_FILE=str(self.owner_file))
        with path.open('a') as log:
            self.process=subprocess.Popen(['bash',str(Path.home()/'bin/start-navigation.sh')],
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True,env=environment)

    def poll(self):
        now=time.monotonic()
        if self.owner_file is not None and self.process is not None and not self.process_owned:
            try:self.process_owned=self.owner_file.read_text().strip()==str(self.process.pid)
            except OSError:pass
        server_stopped=self.closed and self.process_owned and self.process is not None and self.process.poll() is not None
        if server_stopped or (self.cancelled_at is not None and now-self.cancelled_at>10):
            for future in list(self.pending_arms|self.pending_results|self.barrier):future.cancel()
            self.pending_arms.clear();self.pending_results.clear();self.barrier.clear()
            # A cancelled send future is NOT a server-side cancel. Keep unknown acceptances
            # traceable and block new sends until they can be cancelled, or our server exits.
            if server_stopped:
                for future in list(self.pending_goals):future.cancel()
                self.pending_goals.clear()
        if self.closed:return
        if self.generation is not None and now-self.last_heartbeat>.2:
            self.last_heartbeat=now
            self.heartbeat_pub.publish(String(data=json.dumps({'owner':self.owner,'generation':self.generation})))
        for name,future in list(self.state_futures.items()):
            if future.done():
                try:
                    data=self.response(future)
                    self.lifecycle[name]=data.current_state.id if data else 0
                    self.lifecycle_received[name]=now
                except Exception:self.lifecycle[name]=0
                self.state_futures.pop(name)
            elif now-self.state_requested[name]>3:
                self.states[name].remove_pending_request(future);future.cancel()
                self.state_futures.pop(name);self.lifecycle[name]=0
        if self.phase!='offline' and now-self.last_query>1:
            self.last_query=now
            for name,client in self.states.items():
                if name not in self.state_futures and client.service_is_ready():
                    self.state_futures[name]=client.call_async(GetState.Request())
                    self.state_requested[name]=now
        if self.phase=='starting':
            if self.ready():self.phase='ready';self.text='导航服务就绪；选择空地，发送目标。'
            elif self.process is not None and self.process.poll() is not None:
                self.phase='error';self.text='导航服务未就绪，请查看导航日志。'
            elif self.started_at and now-self.started_at>90:
                self.phase='error';self.text='导航启动超时，保持停止；请查看日志后重新启动导航。'
                if self.process_owned and self.process is not None and self.process.poll() is None:
                    try:self.process.send_signal(signal.SIGINT)
                    except ProcessLookupError:pass
        if self.phase=='draining' and not self.barrier and self.node.get_clock().now().nanoseconds>self.barrier_stamp:
            self.navigate(self.epoch)
        if self.phase in ('planning','reserving','draining','accepting','activating') and now-self.phase_started>60:
            self.fail('导航请求超时，保持停止。')
        if self.generation is not None and now-self.router_received>2:
            self.cancel('控制服务中断，导航已停止。',override=False)

    def pose_message(self,target):
        x,y,yaw=target;pose=PoseStamped()
        pose.header.frame_id='map';pose.header.stamp=self.node.get_clock().now().to_msg()
        pose.pose.position.x=x;pose.pose.position.y=y
        pose.pose.orientation.z=math.sin(yaw/2);pose.pose.orientation.w=math.cos(yaw/2)
        return pose

    def send(self,target):
        if self.closed:return False
        if self.generation is not None or self.phase in ('planning','reserving','draining','accepting','activating','moving') or self.result_pending or self.pending_arms or self.pending_goals or self.pending_results or self.barrier:
            self.text='请先取消并等待上一个任务结束。';return False
        if not self.ready():self.text='请先启动导航服务并等待就绪。';return False
        if not self.router.get('navigation_healthy'):
            self.text='定位或导航传感器未就绪，请先保持建图运行。';return False
        if len(target)!=3 or not all(math.isfinite(v) for v in target):
            self.text='目标坐标必须是有限数字。';return False
        self.epoch+=1;epoch=self.epoch
        self.owner=uuid.uuid4().hex;self.generation=None
        self.intent_generation=int(self.router['generation']);self.cancelled_at=None
        self.target=target;self.result_code=None;self.distance=None;self.path=None
        self.current_pose=None
        self.failure_kind=''
        self.phase='planning';self.phase_started=time.monotonic();self.text='正在计算真实地图中的路线……'
        goal=ComputePathToPose.Goal()
        goal.goal=self.pose_message(target);goal.planner_id='GridBased';goal.use_start=False
        self.request_goal(self.plan_client,goal,self.planned,epoch,planning=True)
        return True

    def request_goal(self,client,goal,callback,epoch,planning=False):
        pending=client.send_goal_async(goal,**({} if planning else {'feedback_callback':lambda d:self.feedback(d,epoch)}))
        self.pending_goals.add(pending)
        def accepted(future):
            self.pending_goals.discard(future)
            try:handle=self.response(future)
            except Exception as error:
                if epoch==self.epoch:self.fail('请求未完成：'+str(error))
                return
            if handle is None or not handle.accepted:
                if epoch==self.epoch:self.fail('规划或导航请求未被接受')
                return
            self.observe_result(handle,callback,epoch)
            if epoch!=self.epoch or self.closed:
                handle.cancel_goal_async();return
            if planning:self.plan_handle=handle
            else:
                self.handle=handle;self.result_pending=True
                self.phase='activating'
                self.control_request(NavigationControl.Request.ACTIVATE,epoch,self.activated)
        pending.add_done_callback(accepted)

    def observe_result(self,handle,callback,epoch):
        future=handle.get_result_async();self.pending_results.add(future)
        def result(done):
            self.pending_results.discard(done)
            if epoch==self.epoch and not self.closed:callback(done,epoch)
        future.add_done_callback(result)

    def planned(self,future,epoch):
        self.plan_handle=None
        try:
            result=self.response(future)
            if result is None or result.status!=GoalStatus.STATUS_SUCCEEDED or result.result.error_code!=0 or not self.valid_path(result.result.path):
                self.fail('没有可行路线，请选择已知空地或继续补图。',kind='planning');return
            self.path=result.result.path;self.last_plan_size=len(self.path.poses)
            if self.path_validator is not None and not self.path_validator(self.path):
                self.fail('路线超出本轮探索范围，保持停止。',kind='planning');return
        except Exception as error:self.fail('读取规划结果失败：'+str(error));return
        self.phase='reserving';self.phase_started=time.monotonic()
        self.control_request(NavigationControl.Request.RESERVE,epoch,self.reserved)

    def control_request(self,command,epoch,callback):
        owner=self.owner
        expected=self.intent_generation if command==NavigationControl.Request.RESERVE else self.generation
        pending=self.control.call_async(NavigationControl.Request(owner=owner,command=command,expected_generation=expected))
        self.pending_arms.add(pending)
        def completed(future):
            self.pending_arms.discard(future)
            try:data=self.response(future)
            except Exception:data=None
            if epoch!=self.epoch or self.closed:
                if data is not None and data.success:self.release(owner,data.generation)
                return
            if data is None or not data.success:
                self.fail('导航未接管：'+(data.message if data else '请求中断'));return
            callback(data,epoch)
        pending.add_done_callback(completed)

    def reserved(self,data,epoch):
        self.generation=data.generation;self.phase='draining';self.phase_started=time.monotonic()
        self.text='正在清理上次任务，保持停止……'
        self.drain_action(['/navigate_to_pose','/follow_path'],epoch)

    def drain_action(self,names,epoch):
        if epoch!=self.epoch or self.closed:return
        stamp=self.node.get_clock().now();self.barrier_stamp=stamp.nanoseconds
        if not names:return
        cancel,result_client,kind=self.actions[names[0]]
        request=CancelGoal.Request();request.goal_info.stamp=stamp.to_msg()
        future=cancel.call_async(request);self.barrier.add(future)
        def cancelled(done):
            self.barrier.discard(done)
            if epoch!=self.epoch or self.closed:return
            try:
                reply=self.response(done)
                if reply is None or reply.return_code!=0:raise RuntimeError('取消旧任务失败')
                remaining=set()
                # Drain the BT before the controller: an old BT may still be halting FollowPath.
                for goal in reply.goals_canceling:
                    request=kind.Impl.GetResultService.Request(goal_id=goal.goal_id)
                    terminal=result_client.call_async(request);remaining.add(terminal);self.barrier.add(terminal)
                    def ended(future):
                        self.barrier.discard(future);remaining.discard(future)
                        if epoch!=self.epoch or self.closed:return
                        try:
                            response=self.response(future)
                            if response is None or response.status not in (GoalStatus.STATUS_SUCCEEDED,GoalStatus.STATUS_CANCELED,GoalStatus.STATUS_ABORTED):
                                raise RuntimeError('旧任务未结束')
                            if not remaining:self.drain_action(names[1:],epoch)
                        except Exception as error:self.fail(str(error))
                    terminal.add_done_callback(ended)
                if not remaining:self.drain_action(names[1:],epoch)
            except Exception as error:self.fail('保持停止：'+str(error))
        future.add_done_callback(cancelled)

    def navigate(self,epoch):
        self.phase='accepting';self.phase_started=time.monotonic()
        request=NavigateToPose.Goal();request.pose=self.pose_message(self.target)
        self.request_goal(self.goal_client,request,self.finished,epoch)

    def activated(self,data,epoch):
        self.phase='moving';self.text='沿规划路线前往目标；可随时手动接管或取消。'

    def feedback(self,data,epoch):
        if epoch==self.epoch and self.result_pending:
            pose=data.feedback.current_pose
            if pose.header.frame_id=='map' and all(math.isfinite(v) for v in (pose.pose.position.x,pose.pose.position.y)):
                self.current_pose=(pose.pose.position.x,pose.pose.position.y)
            self.distance=data.feedback.distance_remaining
            if self.phase=='moving':
                self.text='仿真短暂停顿，已停车等待新数据。' if self.router and self.router.get('mode')=='paused' else f'正在导航 · 剩余路线约 {self.distance:.2f} 米'

    def release(self,owner,generation):
        if generation is not None and self.control.service_is_ready():
            self.control.call_async(NavigationControl.Request(owner=owner,command=NavigationControl.Request.RELEASE,expected_generation=generation))

    def fail(self,text,kind='control'):
        self.cancel(text,override=False);self.phase='error';self.failure_kind=kind

    def finished(self,future,epoch):
        self.result_pending=False;self.handle=None
        self.release(self.owner,self.generation);self.generation=None;self.epoch+=1
        try:
            data=self.response(future)
            if data is None:raise RuntimeError('结果请求中断')
            self.result_code=data.status
            if data.status==GoalStatus.STATUS_SUCCEEDED:
                self.phase='arrived';self.text='已到达目标并停止。'
            elif data.status==GoalStatus.STATUS_CANCELED:
                self.phase='cancelled';self.text='导航已取消。'
            else:self.phase='error';self.text='导航未完成并已停止，请检查路线、定位或障碍物。'
        except Exception as error:self.fail('导航结果不可读：'+str(error))

    def cancel(self,text='导航已取消，保持停止。',release=True,override=True):
        self.epoch+=1;self.cancelled_at=time.monotonic()
        if override:self.stop_pub.publish(Twist())
        if release:self.release(self.owner,self.generation)
        self.generation=None
        if self.plan_handle is not None:self.plan_handle.cancel_goal_async();self.plan_handle=None
        if self.handle is not None:self.handle.cancel_goal_async();self.handle=None
        self.result_pending=False;self.phase='cancelled';self.text=text

    def close(self):
        if self.closed:return
        self.closed=True;self.cancel('正在停止导航……')
        if self.process is not None and self.process.poll() is None:
            try:self.process.send_signal(signal.SIGINT)
            except ProcessLookupError:pass

    def stopped(self):
        result=not (self.pending_arms or self.pending_goals or self.pending_results or self.barrier) and (self.process is None or self.process.poll() is not None)
        if result and self.owner_file is not None:self.owner_file.unlink(missing_ok=True)
        return result
