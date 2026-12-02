#!/usr/bin/env python3
"""Single drive publisher; manual takeover and wall-clock navigation watchdog."""
import fcntl
import json
import math
import os
from pathlib import Path
import signal
import threading
import time
os.environ['ROS_DOMAIN_ID']='42'
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState, Imu, PointCloud2
from rosgraph_msgs.msg import Clock as ClockMessage
from std_msgs.msg import String, Bool
import teleop_settings
from robotdog_navigation_interfaces.srv import NavigationControl
from controller_manager_msgs.srv import ListControllers
from tf2_ros import Buffer, TransformListener, TransformException
from navigation_core import CommandAuthority, bound_navigation, ZERO


def values(message):
    return (message.linear.x,message.linear.y,message.linear.z,
            message.angular.x,message.angular.y,message.angular.z)


def message(vector):
    result=Twist()
    result.linear.x,result.linear.y,result.linear.z=vector[:3]
    result.angular.x,result.angular.y,result.angular.z=vector[3:]
    return result


def main():
    cache=Path.home()/'.cache';cache.mkdir(exist_ok=True)
    lock=(cache/'robotdog-command-router.lock').open('a')
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:raise SystemExit('Drive command router already running')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=rclpy.create_node('robotdog_command_router',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
    import yaml
    from ament_index_python.packages import get_package_share_directory
    config=Path(get_package_share_directory('unitree_go2_sim'))/'config/navigation.yaml'
    follow=yaml.safe_load(config.read_text())['controller_server']['ros__parameters']['FollowPath']
    linear_limit=float(follow['desired_linear_vel']);angular_limit=float(follow['rotate_to_heading_angular_vel'])
    bound_navigation(ZERO,linear_limit,angular_limit)  # Validate before publishing any drive command.
    authority=CommandAuthority()
    assist=teleop_settings.StraightAssist()
    try:assist_enabled=teleop_settings.load_assist()
    except (OSError,ValueError,KeyError,TypeError):assist_enabled=True
    odom_pose=None
    odom_stamp=None
    drive=node.create_publisher(Twist,'/robotdog/drive_cmd_vel',10)
    state=node.create_publisher(String,'/robotdog/control_state',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    received={}
    joint_count=0
    posture=False
    last_roll=None;last_pitch=None;health_details={}
    clock_stamp=None
    navigation_stamp=None
    future_drops=0
    controller_ready=False
    controller_reply=0.
    controller_query=0.
    pending=None
    controller=node.create_client(ListControllers,'/controller_manager/list_controllers')
    buffer=Buffer(node=node)
    listener=TransformListener(buffer,node)
    wall=Clock(clock_type=ClockType.STEADY_TIME)

    def joints(data):
        nonlocal joint_count
        joint_count=len(data.name) if all(math.isfinite(v) for v in data.position) else 0
        received['joints']=time.monotonic()

    def imu(data):
        nonlocal posture,last_roll,last_pitch
        q=data.orientation
        norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w
        posture=False
        if math.isfinite(norm) and .8<norm<1.2:
            roll=math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y))
            pitch=math.asin(max(-1.,min(1.,2*(q.w*q.y-q.z*q.x))))
            last_roll,last_pitch=roll,pitch
            posture=abs(roll)<=.45 and abs(pitch)<=.45
        received['imu']=time.monotonic()

    def clock(data):
        nonlocal clock_stamp
        stamp=(data.clock.sec,data.clock.nanosec)
        authority.observe_clock(data.clock.sec+data.clock.nanosec*1e-9,time.monotonic())
        if stamp!=clock_stamp:
            received['clock']=time.monotonic()
            clock_stamp=stamp

    def health():
        nonlocal health_details
        now=time.monotonic()
        fresh=lambda key:now-received.get(key,-math.inf)<2
        healthy=joint_count==12 and posture and fresh('joints') and fresh('imu') and controller_ready and now-controller_reply<3
        transforms=False
        if fresh('points'):
            try:
                transform=buffer.lookup_transform('map','base_footprint',rclpy.time.Time())
                age=(node.get_clock().now()-rclpy.time.Time.from_msg(transform.header.stamp)).nanoseconds/1e9
                transforms=abs(age)<1
            except TransformException:
                pass
        navigation=healthy and fresh('odom') and fresh('points') and fresh('depth_points') and fresh('clock') and transforms
        health_details={'joint_count':joint_count,'posture_ok':posture,'roll_rad':last_roll,'pitch_rad':last_pitch,
            'joint_age':now-received.get('joints',now),'imu_age':now-received.get('imu',now),
            'controller_ready':controller_ready,'controller_age':now-controller_reply,
            'odom_fresh':fresh('odom'),'points_fresh':fresh('points'),'depth_points_fresh':fresh('depth_points'),'clock_fresh':fresh('clock'),'map_tf_fresh':transforms}
        return healthy,navigation

    def manual(data):
        authority.manual(values(data),time.monotonic())
        # Route callbacks and timer ticks through the same feedback correction.
        drive.publish(message(output_velocity()))

    def odometry(data):
        nonlocal odom_pose,odom_stamp
        p=data.pose.pose;q=p.orientation
        odom_pose=(p.position.x,p.position.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
        odom_stamp=data.header.stamp.sec+data.header.stamp.nanosec*1e-9
        received['odom']=time.monotonic()

    def configure_assist(data):
        nonlocal assist_enabled
        assist_enabled=data.data
        assist.reset()

    def output_velocity():
        output=authority.output(time.monotonic(),*health())
        if authority.mode in ('reserved','navigation','paused'):
            assist.reset()
            return bound_navigation(output,linear_limit,angular_limit)
        age=node.get_clock().now().nanoseconds/1e9-odom_stamp if odom_stamp is not None else math.inf
        pose=odom_pose if time.monotonic()-received.get('odom',-math.inf)<2 and -.2<=age<.25 else None
        return assist.apply(output,pose,enabled=assist_enabled,max_turn=angular_limit)

    def heartbeat(data):
        try:
            item=json.loads(data.data)
            authority.heartbeat(item['owner'],item['generation'],time.monotonic())
        except (ValueError,KeyError,TypeError):pass

    def enable(request,response):
        if request.command==NavigationControl.Request.RESERVE:
            response.success,reason=authority.arm(time.monotonic(),health()[1],request.owner,request.expected_generation)
        elif request.command==NavigationControl.Request.ACTIVATE:
            response.success=health()[1] and authority.activate(request.owner,request.expected_generation,
                time.monotonic(),node.get_clock().now().nanoseconds/1e9)
            reason='本次任务开始接收新速度' if response.success else '控制权或导航数据已变化'
        else:
            response.success=authority.release(request.owner,request.expected_generation)
            reason=authority.reason if response.success else '控制权已更改，旧请求未生效'
            if response.success:drive.publish(Twist())
        response.generation=authority.generation
        response.message=reason
        publish_state()
        return response

    def publish_state():
        healthy,navigation=health()
        state.publish(String(data=json.dumps({'mode':authority.mode,'generation':authority.generation,
            'manual_revision':authority.manual_revision,'health_details':health_details,
            'straight_assist':{'enabled':assist_enabled,'state':assist.state},
            'navigation_limits':{'linear_mps':linear_limit,'angular_radps':angular_limit},
            'owner':authority.owner,'reason':authority.reason,'motion_healthy':healthy,'navigation_healthy':navigation,
            'clock_seconds':node.get_clock().now().nanoseconds/1e9,'navigation_source_stamp':navigation_stamp,
            'navigation_input_age':time.monotonic()-received['navigation'] if 'navigation' in received else None,
            'navigation_accepted_age':time.monotonic()-authority.nav_time if authority.nav_time is not None else None,
            'navigation_future_drops':future_drops},ensure_ascii=False)))

    def tick():
        nonlocal pending,controller_query,controller_reply,controller_ready
        now=time.monotonic()
        if pending is not None and pending.done():
            try:
                controller_ready=any(v.name=='joint_group_effort_controller' and v.state=='active' for v in pending.result().controller)
                controller_reply=now
            except Exception:controller_ready=False
            pending=None
        if pending is not None and now-controller_query>3:
            controller.remove_pending_request(pending)
            pending=None;controller_ready=False
        if pending is None and now-controller_query>1 and controller.service_is_ready():
            pending=controller.call_async(ListControllers.Request());controller_query=now
        before=authority.mode
        output=output_velocity()
        drive.publish(message(output))
        if before in ('reserved','navigation','paused') and authority.mode=='stopped':
            node.get_logger().warning(authority.reason+' '+json.dumps(health_details,ensure_ascii=False))

    node.create_subscription(Twist,'/cmd_vel',manual,10)
    def navigation(data):
        nonlocal navigation_stamp,future_drops
        received['navigation']=time.monotonic()
        stamp=data.header.stamp.sec+data.header.stamp.nanosec*1e-9
        navigation_stamp=stamp
        if stamp>node.get_clock().now().nanoseconds/1e9+.2:
            future_drops+=1;return
        authority.navigation(values(data.twist),time.monotonic(),stamp,healthy=health()[1])
    node.create_subscription(TwistStamped,'/navigation/cmd_vel',navigation,1)
    node.create_subscription(String,'/robotdog/navigation/heartbeat',heartbeat,10)
    node.create_subscription(JointState,'/joint_states',joints,qos_profile_sensor_data)
    node.create_subscription(Imu,'/imu/data',imu,qos_profile_sensor_data)
    node.create_subscription(Odometry,'/odom',odometry,qos_profile_sensor_data)
    node.create_subscription(Bool,'/robotdog/straight_assist_enabled',configure_assist,10)
    node.create_subscription(PointCloud2,'/navigation/obstacles',lambda _:received.update(points=time.monotonic()),qos_profile_sensor_data)
    node.create_subscription(PointCloud2,'/navigation/depth_obstacles',lambda _:received.update(depth_points=time.monotonic()),qos_profile_sensor_data)
    node.create_subscription(ClockMessage,'/clock',clock,qos_profile_sensor_data)
    node.create_service(NavigationControl,'/robotdog/navigation/control',enable)
    node.create_timer(.05,tick,clock=wall)
    node.create_timer(.25,publish_state,clock=wall)
    stopped=threading.Event()
    signal.signal(signal.SIGINT,lambda *_:stopped.set())
    signal.signal(signal.SIGTERM,lambda *_:stopped.set())
    try:
        while not stopped.is_set() and rclpy.ok():rclpy.spin_once(node,timeout_sec=.05)
    finally:
        if rclpy.ok():
            for _ in range(3):drive.publish(Twist());rclpy.spin_once(node,timeout_sec=0)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
        lock.close()


if __name__=='__main__':main()
