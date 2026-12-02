#!/usr/bin/env python3
"""Real Nav2 action/motion verification. Truth is read only for evaluation."""
import argparse
import csv
import datetime
import json
import math
import os
from pathlib import Path
import time
os.environ['ROS_DOMAIN_ID']='42'
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid,Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from tf2_ros import Buffer,TransformListener,TransformException
from navigation_core import validate_goal
from navigation_session import NavigationSession


def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def wrap(v):return math.atan2(math.sin(v),math.cos(v))


class Verification(Node):
    def __init__(self):
        super().__init__('robotdog_navigation_verification',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.session=NavigationSession(self)
        self.latest={};self.received={};self.trace=[]
        self.buffer=Buffer(node=self);self.listener=TransformListener(self.buffer,self)
        for key,kind,topic in [('odom',Odometry,'/odom'),('truth',Odometry,'/odom/ground_truth'),
                               ('joints',JointState,'/joint_states'),('drive',Twist,'/robotdog/drive_cmd_vel')]:
            self.create_subscription(kind,topic,lambda m,k=key:self.remember(k,m),qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid,'/map',lambda m:self.remember('map',m),
             QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def remember(self,key,data):
        self.latest[key]=data;self.received[key]=time.monotonic()

    def pump(self,poll=True):
        for _ in range(80):rclpy.spin_once(self,timeout_sec=0)
        if poll:self.session.poll()
        time.sleep(.02)

    def now(self):return self.get_clock().now().nanoseconds*1e-9

    def pose(self,key):
        if time.monotonic()-self.received.get(key,0)>3:raise RuntimeError('Stale '+key)
        p=self.latest[key].pose.pose
        return p.position.x,p.position.y,yaw(p.orientation)

    def map_pose(self):
        p=self.buffer.lookup_transform('map','base_footprint',rclpy.time.Time()).transform
        return p.translation.x,p.translation.y,yaw(p.rotation)

    def sample(self):
        o,t,m=self.pose('odom'),self.pose('truth'),self.map_pose()
        d=self.latest.get('drive',Twist())
        row={'sim':self.now(),'wall':time.monotonic(),'phase':self.session.phase,
             'drive_x':d.linear.x,'drive_w':d.angular.z,
             **{prefix+'_'+key:value for prefix,p in [('odom',o),('truth',t),('map',m)]
                for key,value in zip(('x','y','yaw'),p)}}
        self.trace.append(row);return row

    def ready(self,timeout):
        deadline=time.monotonic()+timeout
        self.session.start()
        while time.monotonic()<deadline:
            self.pump()
            if self.session.ready() and self.session.router.get('navigation_healthy') and 'map' in self.latest:
                try:
                    self.pose('truth');self.pose('odom');self.map_pose()
                    if len(self.latest['joints'].position)==12:return
                except (KeyError,RuntimeError,TransformException):pass
        raise TimeoutError('Navigation not ready: '+self.session.text+' '+str(self.session.router))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--goal',type=float,nargs=3,metavar=('X','Y','DEG'))
    parser.add_argument('--distance',type=float,default=1.)
    parser.add_argument('--timeout',type=float,default=360.)
    parser.add_argument('--interrupt',choices=['cancel','manual','session-loss'])
    parser.add_argument('--interrupt-after',type=float,default=2.)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    output=args.output or Path.home()/'.local/share/robotdog/navigation-tests'/datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    output.mkdir(parents=True,exist_ok=False)
    rclpy.init();node=Verification();report={'status':'FAIL','truth_role':'evaluation only; fixed registration at start'}
    try:
        node.ready(120);start=node.sample();m=node.map_pose();t=node.pose('truth')
        target=tuple(args.goal[:2])+ (math.radians(args.goal[2]),) if args.goal else (
            m[0]+args.distance*math.cos(m[2]),m[1]+args.distance*math.sin(m[2]),m[2])
        target=validate_goal(*target,node.latest['map'])
        report.update(target=target,start=start,joints=len(node.latest['joints'].position))
        # A single fixed map->truth registration; never use this transform for control.
        angle=t[2]-m[2];c,s=math.cos(angle),math.sin(angle)
        expected=(t[0]+c*(target[0]-m[0])-s*(target[1]-m[1]),
                  t[1]+s*(target[0]-m[0])+c*(target[1]-m[1]),wrap(target[2]+angle))
        report['expected_truth_endpoint']=expected
        assert node.session.send(target),node.session.text
        deadline=time.monotonic()+args.timeout;moving_at=None;interrupted=False;loss_until=0.
        while time.monotonic()<deadline:
            node.pump(poll=time.monotonic()>=loss_until);row=node.sample()
            if node.session.phase=='moving' and moving_at is None:moving_at=node.now()
            if args.interrupt and moving_at is not None and node.now()-moving_at>=args.interrupt_after and not interrupted:
                interrupted=True;report['interruption_pose']=row
                if args.interrupt=='cancel':node.session.cancel()
                elif args.interrupt=='manual':node.session.stop_pub.publish(Twist())
                else:loss_until=time.monotonic()+2.5
            if node.session.phase in ('arrived','error','cancelled'):break
        else:raise TimeoutError('Goal timeout: '+node.session.text)
        end=node.sample();report.update(end=end,phase=node.session.phase,message=node.session.text,
                 action_status=node.session.result_code,plan_poses=node.session.last_plan_size,
                 physical_displacement_m=math.hypot(end['truth_x']-t[0],end['truth_y']-t[1]),
                 map_endpoint_error_m=math.hypot(end['map_x']-target[0],end['map_y']-target[1]),
                 truth_endpoint_error_m=math.hypot(end['truth_x']-expected[0],end['truth_y']-expected[1]),
                 truth_yaw_error_rad=abs(wrap(end['truth_yaw']-expected[2])))
        # Wait for physical settling, then measure a separate quiet interval.
        settle=node.now();wall=time.monotonic()
        while node.now()-settle<2 and time.monotonic()-wall<30:node.pump();node.sample()
        quiet=node.sample();settle=node.now();wall=time.monotonic();quiet_rows=[]
        while node.now()-settle<2 and time.monotonic()-wall<30:
            node.pump();quiet_rows.append(node.sample())
        final=node.sample()
        report.update(stop_drift_m=math.hypot(final['truth_x']-quiet['truth_x'],final['truth_y']-quiet['truth_y']),
             stopped_drive_max=max([max(abs(r['drive_x']),abs(r['drive_w'])) for r in quiet_rows] or [math.inf]),
             realtime_factor=(final['sim']-start['sim'])/(final['wall']-start['wall']),interrupted=interrupted)
        assert report['stop_drift_m']<.03 and report['stopped_drive_max']<1e-6,'Did not remain stopped'
        if args.interrupt:
            assert interrupted and node.session.phase=='cancelled','Interruption did not cancel navigation'
            assert node.session.phase!='moving','Navigation resumed'
        else:
            assert node.session.phase=='arrived' and report['action_status']==4,'Nav2 did not succeed'
            assert report['physical_displacement_m']>.20,'No physical body motion'
            assert report['truth_endpoint_error_m']<.30,'Physical endpoint error exceeds 30cm'
            assert report['truth_yaw_error_rad']<.35,'Physical heading error exceeds 0.35rad'
        report['status']='PASS'
    except Exception as error:
        report['error']=str(error);node.session.cancel('验证停止')
    finally:
        node.session.close();deadline=time.monotonic()+15
        while not node.session.stopped() and time.monotonic()<deadline:node.pump()
        if node.trace:
            with (output/'trace.csv').open('w',newline='') as stream:
                writer=csv.DictWriter(stream,fieldnames=node.trace[0].keys());writer.writeheader();writer.writerows(node.trace)
        (output/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
        print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
        node.destroy_node();rclpy.shutdown()
    raise SystemExit(0 if report['status']=='PASS' else 1)


if __name__=='__main__':main()
