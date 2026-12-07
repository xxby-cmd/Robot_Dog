#!/usr/bin/env python3
"""Live mapping controls alongside the original walking panel."""
import datetime
from collections import OrderedDict
import fcntl
import math
import os
from pathlib import Path
import queue
import signal
import subprocess
import threading
import time
import tkinter as tk
from panel_surface import PanelSurface
from tkinter import filedialog, ttk

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan, PointCloud2, Image
from sensor_msgs_py import point_cloud2
from map_3d_view import SurfaceView, depth_camera_preview, display_occupancy
from sensor_measurements import depth_array
from yolo_runtime import rgb_array
from vision_panel import start_detector, stop_detector
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import Buffer, TransformListener, TransformException
from slam_session import MAPS, save_session, load_session
from navigation_session import NavigationSession
from exploration_session import ExplorationSession
from object_search import ObjectSearch
from object_search_core import LABELS
from navigation_core import pixel_goal, world_pixel, validate_goal, map_yaw, fresh_timestamp


def main(parent=None, compact=False):
    lock = (Path.home()/'.cache/robot-dog-slam-panel.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        return
    panel = PanelSurface(parent, 'Go2 · 建图与导航', 980, 690)
    node = rclpy.create_node('robotdog_mapping_panel',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
    navigation = NavigationSession(node)
    stop_pub = node.create_publisher(Twist,'/cmd_vel',10)
    frames, received, received_sim = {}, {}, {}

    def remember(name, message):
        frames[name], received[name] = message, time.monotonic()
        received_sim[name] = node.get_clock().now().nanoseconds/1e9

    node.create_subscription(OccupancyGrid,'/map',lambda msg:remember('map',msg),
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(LaserScan,'/slam/scan',lambda msg:remember('scan',msg),
                             rclpy.qos.qos_profile_sensor_data)
    node.create_subscription(Odometry,'/odom',lambda msg:remember('odom',msg),10)
    buffer = Buffer(node=node)
    listener = TransformListener(buffer,node)
    panel.attach(node)
    root = panel.root
    process, closing, busy = None, False, False
    messages = queue.Queue()
    status = tk.StringVar(value='先在行走面板启动传感器仿真，再点击“开始建图”。')
    detail = tk.StringVar(value='等待激光与里程计')
    if not compact:
        tk.Label(root,text='建图与导航',font=('Noto Sans CJK SC',18,'bold')).pack(pady=(10,4))
    header=tk.Frame(root)
    header.pack(fill='x',padx=6,pady=3)
    hints=tk.Label(root,text='白已充分观测空地 · 灰未充分观测 · 深色障碍观测 · 绿路线 · 蓝位置 · 红目标 · 橙探索　三维：左键拖动旋转 · 滚轮缩放 · 双击复位 · 形状来自实测体素 · 狗视角为同帧RGB-D',font=('Noto Sans CJK SC',9),wraplength=700)
    maps=tk.Frame(root)
    map2d,map3d,camera_host=[tk.Frame(maps,bd=1,relief='solid') for _ in range(3)]
    tk.Label(map2d,text='二维地图',font=('Noto Sans CJK SC',10,'bold')).pack(fill='x')
    canvas=tk.Canvas(map2d,bg='#adb5bd',highlightthickness=0,width=1,height=1)
    live3d=SurfaceView(map3d)
    view_evidence=tk.BooleanVar(value=False)
    tk.Checkbutton(live3d.heading,text='观测方向',variable=view_evidence,
                   command=lambda:live3d.set_view_evidence(view_evidence.get())).pack(side='right')
    camera_view=SurfaceView(camera_host)
    camera_view.set_camera_mode(True)
    recognition=tk.BooleanVar(value=False)
    detector_process=None
    detector_handle=None
    detector_started=0.
    detector_stop_time=0.
    def stop_recognition():
        nonlocal detector_stop_time
        if detector_process is not None and detector_process.poll() is None and not detector_stop_time:
            detector_stop_time=time.monotonic()
            stop_detector(detector_process)
    def toggle_recognition():
        nonlocal detector_process,detector_handle,detector_started,detector_stop_time
        if not recognition.get():
            stop_recognition();return
        if detector_process is not None:
            recognition.set(not bool(detector_stop_time));return
        handle=None
        try:
            handle=(Path.home()/'.cache/robotdog-vision-panel.lock').open('a')
            fcntl.flock(handle,fcntl.LOCK_EX|fcntl.LOCK_NB)
            detector_process=start_detector()
            detector_handle=handle
            detector_started=time.monotonic()
            detector_stop_time=0.
        except (BlockingIOError,OSError):
            if handle is not None:handle.close()
            recognition.set(False)
            status.set('识别未完成：已有检测窗口或启动失败。')
    tk.Checkbutton(camera_view.heading,text='识别',variable=recognition,indicatoron=False,command=toggle_recognition,padx=3).pack(side='right')
    node.create_subscription(Image,'/yolo/image',lambda msg:remember('detected',msg),rclpy.qos.qos_profile_sensor_data)
    def poll_recognition():
        nonlocal detector_process,detector_handle,detector_stop_time
        if detector_process is None:return
        code=detector_process.poll()
        if code is not None:
            if not detector_stop_time and code:status.set('识别进程已退出；相机画面仍可使用。')
            detector_process=None;recognition.set(False);detector_stop_time=0.
            if detector_handle is not None:detector_handle.close();detector_handle=None
        elif detector_stop_time and time.monotonic()-detector_stop_time>12:
            try:os.killpg(detector_process.pid,signal.SIGTERM)
            except ProcessLookupError:pass
    last_cloud=None
    camera_frames={kind:OrderedDict() for kind in ('rgb','depth')}
    camera_pair=None
    last_camera=None
    def receive_camera(kind,msg):
        nonlocal camera_pair
        # Exact same acquisition time, dimensions and optical frame.
        key=(msg.header.stamp.sec,msg.header.stamp.nanosec,msg.header.frame_id,msg.width,msg.height)
        camera_frames[kind][key]=msg
        while len(camera_frames[kind])>5:camera_frames[kind].popitem(last=False)
        if key in camera_frames['rgb'] and key in camera_frames['depth']:
            camera_pair=(key,camera_frames['rgb'][key],camera_frames['depth'][key],time.monotonic())
    for kind,topic in [('rgb','/d455/image'),('depth','/d455/depth_image')]:
        node.create_subscription(Image,topic,lambda msg,kind=kind:receive_camera(kind,msg),rclpy.qos.qos_profile_sensor_data)
    node.create_subscription(PointCloud2,'/robotdog/map_3d',lambda msg:remember('cloud3d',msg),
        QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    display=tk.StringVar(value='both')
    preferred='both'
    current_mode='mapping'
    layout_key=None
    def show_maps():
        nonlocal layout_key
        value=display.get()
        if value==layout_key:return
        layout_key=value
        for row in (0,1):maps.rowconfigure(row,weight=0,uniform='')
        for col in (0,1):maps.columnconfigure(col,weight=0,uniform='')
        for view in (map2d,map3d,camera_host):view.grid_forget()
        if value=='both':
            maps.columnconfigure((0,1),weight=1,uniform='top_views')
            maps.rowconfigure(0,weight=2);maps.rowconfigure(1,weight=3)
            map2d.grid(row=0,column=0,sticky='nsew',padx=(0,3),pady=(0,3))
            camera_host.grid(row=0,column=1,sticky='nsew',padx=(3,0),pady=(0,3))
            map3d.grid(row=1,column=0,columnspan=2,sticky='nsew',pady=(3,0))
        else:
            maps.rowconfigure(0,weight=1);maps.columnconfigure(0,weight=1)
            {'2d':map2d,'3d':map3d,'focus':camera_host}[value].grid(row=0,column=0,sticky='nsew')
    def set_display():
        nonlocal preferred
        if current_mode=='mapping':preferred=display.get()
        show_maps()
    for text,value in [('总览','both'),('二维','2d'),('狗视角','focus'),('三维','3d')]:
        tk.Radiobutton(header,text=text,variable=display,value=value,indicatoron=False,command=set_display,padx=12,pady=3).pack(side='left',expand=True,fill='x',padx=1)
    maps.bind('<Configure>',lambda event:show_maps())
    footer = tk.Frame(root)
    footer.pack(side='bottom',fill='x',padx=6,pady=3)
    tabs=tk.Frame(footer) if compact else ttk.Notebook(footer)
    tabs.pack(fill='x')
    mapping_tab,nav_tab,explore_tab,search_tab=(tk.Frame(tabs) for _ in range(4))
    modes={'mapping':mapping_tab,'navigation':nav_tab,'exploration':explore_tab,'search':search_tab}
    if compact:
        mapping_tab.pack(fill='x')
    else:
        for name,label in [('mapping','建图与保存'),('navigation','自动导航'),('exploration','自动探索'),('search','找物品')]:
            tabs.add(modes[name],text=label)
    def set_mode(mode):
        nonlocal current_mode
        current_mode=mode
        if compact:
            for page in modes.values():page.pack_forget()
            modes[mode].pack(fill='x')
        else:tabs.select(modes[mode])
        display.set(preferred if mode=='mapping' else ('both' if mode=='search' else '2d'))
        show_maps()
    controls = tk.Frame(mapping_tab)
    controls.pack(fill='x',pady=2)
    buttons = []
    maps.pack(fill='both',expand=True,padx=6,pady=3)
    canvas.pack(fill='both',expand=True)
    show_maps()
    last_map, photo = None, None
    selecting=False
    goal_values=[tk.StringVar(value='0') for _ in range(3)]
    nav_status=tk.StringVar(value=navigation.text)
    trajectory=[]

    def pose():
        transform = buffer.lookup_transform('map','base_footprint',rclpy.time.Time())
        p,q = transform.transform.translation,transform.transform.rotation
        return p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))

    def stop_motion():
        object_search.stop('地图操作已停止寻找。',cancel=False)
        exploration.stop('地图操作已停止探索。',cancel=False)
        for _ in range(3):
            stop_pub.publish(Twist())

    def map_is_fresh():
        # /map may republish an unchanged grid with its last scan timestamp.
        # Check receipt in ROS time, not host speed or accepted-scan movement.
        return ('map' in frames and frames['map'].header.frame_id=='map' and
                fresh_timestamp(received_sim.get('map'),
                                node.get_clock().now().nanoseconds/1e9,3.))

    def exploration_snapshot():
        if busy:raise RuntimeError('正在保存或加载地图')
        if not map_is_fresh() or time.monotonic()-received.get('scan',0)>3 or time.monotonic()-received.get('odom',0)>3:
            raise RuntimeError('等待新鲜地图、激光与里程计')
        try:return frames['map'],pose()
        except TransformException as error:raise RuntimeError('等待有效地图定位') from error

    exploration=ExplorationSession(navigation,exploration_snapshot)
    panel.exploration=exploration
    object_search=ObjectSearch(node,buffer,exploration,exploration_snapshot,
                               lambda:detector_process is not None and detector_process.poll() is None and not detector_stop_time)
    search_status=tk.StringVar(value=object_search.text)
    search_label=tk.StringVar(value='椅子')
    search_fields=tk.Frame(search_tab);search_fields.pack(fill='x',pady=2)
    tk.Label(search_fields,text='寻找').pack(side='left',padx=4)
    ttk.Combobox(search_fields,textvariable=search_label,values=list(LABELS),state='readonly',width=8).pack(side='left')
    def begin_search():
        if object_search.active:return
        if exploration.active:
            object_search.text='请先停止自主探索。';return
        if not recognition.get():
            recognition.set(True);toggle_recognition()
        if detector_process is None or detector_stop_time:
            object_search.text='识别未启动，请检查相机检测。';return
        object_search.start(search_label.get(),explore_radius.get(),explore_minutes.get())
    tk.Button(search_fields,text='开始寻找',command=begin_search).pack(side='left',expand=True,fill='x',padx=3)
    tk.Button(search_fields,text='停止寻找',command=object_search.stop).pack(side='left',expand=True,fill='x',padx=3)
    tk.Label(search_tab,textvariable=search_status,wraplength=400,justify='left').pack(fill='x',padx=4,pady=3)
    explore_radius=tk.StringVar(value='11' if os.environ.get('ROBOTDOG_SCENE')=='classroom' else '6');explore_minutes=tk.StringVar(value='10')
    explore_status=tk.StringVar(value=exploration.text)
    explore_fields=tk.Frame(explore_tab);explore_fields.pack(fill='x',pady=2)
    for label,value in [('半径 米',explore_radius),('时长 分',explore_minutes)]:
        tk.Label(explore_fields,text=label).pack(side='left',padx=2)
        tk.Entry(explore_fields,textvariable=value,width=5).pack(side='left',padx=2)
    def begin_exploration():
        if object_search.active:
            exploration.text='请先停止寻找任务。';return
        exploration.start(explore_radius.get(),explore_minutes.get())
    def prepare_exploration():
        # Use the same real mapper/stop path; preparation never drives the dog.
        stop_motion()
        start()
        exploration.text='起步准备：已请求建图。先低速前后补充局部地图，再点开始探索；也可近保存位置加载地图。'
    explore_actions=tk.Frame(explore_tab);explore_actions.pack(fill='x',pady=2)
    for col,(label,action) in enumerate([('起步准备',prepare_exploration),('开始探索',begin_exploration),('停止探索',exploration.stop)]):
        tk.Button(explore_actions,text=label,command=action,width=1).grid(row=0,column=col,sticky='ew',padx=1)
        explore_actions.columnconfigure(col,weight=1,uniform='exploration')
    tk.Label(explore_tab,textvariable=explore_status,wraplength=320 if compact else 700,justify='left').pack(fill='x',padx=4,pady=3)

    def start_navigation():
        if not map_is_fresh() or time.monotonic()-received.get('odom',0)>3:
            navigation.text='请先开始建图，等待地图和新鲜里程计。'
            return
        navigation.start()

    def select_goal():
        nonlocal selecting
        object_search.stop('手动选点已停止寻找。')
        exploration.stop('手动选点已停止探索。')
        selecting=True
        display.set('2d');show_maps()
        canvas.configure(cursor='crosshair')
        navigation.text='点击地图中的已知空地，然后发送目标。'

    def choose_goal(event):
        nonlocal selecting
        if not selecting:return
        try:
            grid=frames['map']
            x,y=pixel_goal(event.x,event.y,canvas.winfo_width(),canvas.winfo_height(),grid.info)
            yaw=pose()[2]
            validate_goal(x,y,yaw,grid)
            for field,value in zip(goal_values,(x,y,math.degrees(yaw))):field.set(format(value,'.4f'))
            selecting=False;canvas.configure(cursor='')
            navigation.text='目标已选择；点击“发送目标”开始规划和行走。'
        except (ValueError,KeyError,TransformException) as error:
            navigation.text=str(error)

    def send_goal():
        object_search.stop('手动目标已停止寻找。')
        exploration.stop('手动目标已停止探索。')
        try:
            if not map_is_fresh():raise ValueError('请先开始建图，等待新鲜地图。')
            x,y,degrees=[float(field.get()) for field in goal_values]
            target=validate_goal(x,y,math.radians(degrees),frames['map'])
        except (ValueError,KeyError) as error:
            navigation.text='目标未发送：'+str(error);return
        if navigation.send(target):trajectory.clear()

    canvas.bind('<Button-1>',choose_goal)
    fields=tk.Frame(nav_tab);fields.pack(fill='x',pady=2)
    for label,value in zip(('X 米','Y 米','朝向°'),goal_values):
        tk.Label(fields,text=label).pack(side='left',padx=2)
        tk.Entry(fields,textvariable=value,width=6).pack(side='left',padx=2)
    nav_actions=tk.Frame(nav_tab);nav_actions.pack(fill='x',pady=2)
    for index,(text,callback) in enumerate([('启动导航',start_navigation),('地图选点',select_goal),
                                          ('发送目标',send_goal),('取消导航',lambda:(object_search.stop(),exploration.stop(),navigation.cancel()))]):
        tk.Button(nav_actions,text=text,command=callback,width=1,pady=2).grid(row=0,column=index,sticky='ew',padx=1)
        nav_actions.columnconfigure(index,weight=1,uniform='navigation')
    tk.Label(nav_tab,textvariable=nav_status,wraplength=320 if compact else 700,justify='left').pack(fill='x',padx=4,pady=3)

    def work(operation):
        nonlocal busy
        if busy:
            return
        busy = True
        for button in buttons:
            button.configure(state='disabled')
        def run():
            worker = rclpy.create_node('robotdog_map_files_'+str(os.getpid()))
            try:
                messages.put(('status',operation(worker)))
            except Exception as error:
                messages.put(('status','操作未完成：'+str(error)))
            finally:
                worker.destroy_node()
                messages.put(('done',None))
        threading.Thread(target=run,daemon=True).start()

    def start():
        nonlocal process
        if process is not None and process.poll() is None:
            status.set('建图正在运行；使用左侧行走面板缓慢移动。')
            return
        if time.monotonic()-received.get('odom',0)>3:
            status.set('未收到新鲜里程计。请先启用传感器并启动行走仿真。')
            return
        # An external session is never silently replaced.
        if time.monotonic()-received.get('scan',0)<3:
            status.set('已有建图会话运行，当前窗口显示该会话。')
            return
        log = (Path.home()/'.ros/slam.log').open('a')
        process = subprocess.Popen([str(Path.home()/'bin/start-slam.sh'),'map_3d:=true'],
            stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        log.close()
        status.set('正在启动建图，请缓慢移动。' if compact else '正在等待扫描、坐标转换与地图；可在行走面板缓慢移动。')

    def stop():
        nonlocal process
        stop_motion()
        if process is None or process.poll() is not None:
            status.set('当前窗口未启动独立建图进程。')
            return
        current = process
        def operation(worker):
            os.kill(current.pid,signal.SIGINT)
            current.wait(timeout=30)
            return '建图已停止；已保存的地图保留，行走仿真仍可使用。'
        work(operation)

    def save():
        if not map_is_fresh():
            status.set('尚无新鲜地图，请先开始建图。')
            return
        try:
            current_pose = pose()
        except TransformException:
            status.set('尚无有效地图坐标，请等待建图就绪。')
            return
        stop_motion()
        directory = MAPS/datetime.datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        status.set('正在保存栅格地图和可继续建图的会话……')
        def operation(worker):
            saved=save_session(worker,directory,current_pose)
            worker.get_logger().info('Saved map session: '+str(saved))
            return '已保存：地图和完整建图会话。'
        work(operation)

    def load():
        path = filedialog.askopenfilename(parent=root,title='在保存位置附近加载地图并继续建图',
            initialdir=str(MAPS),filetypes=[('建图会话','session.json')])
        if not path:
            return
        stop_motion()
        status.set('正在加载地图；机器狗需接近该会话保存时的位置和朝向……')
        def operation(worker):
            loaded=load_session(worker,path)
            worker.get_logger().info('Loaded map session: '+str(loaded))
            return '已加载，可继续建图。'
        work(operation)

    for index,(label,command) in enumerate([('开始建图',start),('保存地图',save),('加载并继续',load),('停止建图',stop)]):
        button = tk.Button(controls,text=label,command=command,width=11,pady=2 if compact else 7)
        if compact:
            button.grid(row=index//2,column=index%2,sticky='ew',padx=2,pady=1)
        else:
            button.pack(side='left',padx=4)
        buttons.append(button)
    controls.columnconfigure((0,1),weight=1)
    detail_label=tk.Label(footer,textvariable=detail,wraplength=400)
    status_label=tk.Label(mapping_tab,textvariable=status,wraplength=400,justify='left')
    show_details=not compact
    def refresh_status(*_):
        warning=any(word in status.get() for word in ('未收到','尚无','未完成','未启动独立','已退出','失败','错误','正在保存','正在加载','正在启动','已保存','已加载','已停止'))
        if show_details or warning:
            status_label.pack(fill='x',padx=3,pady=2)
        else:status_label.pack_forget()
    def set_details(enabled):
        nonlocal show_details
        show_details=bool(enabled)
        if show_details:
            hints.pack(after=header,fill='x',padx=3)
            detail_label.pack(fill='x',pady=2)
        else:
            hints.pack_forget();detail_label.pack_forget()
        refresh_status()
    status.trace_add('write',refresh_status)
    set_details(show_details)
    if not compact:
        tk.Label(footer,text='方向控制沿用行走面板；加载前先开始建图，并保持在保存位置附近。\n地图保存在本机 Ubuntu 的 ~/.local/share/robotdog/maps/',
             wraplength=720).pack(pady=(2,10))

    def resize(event):
        if event.widget is not root:
            return
        def labels(parent):
            for widget in parent.winfo_children():
                if isinstance(widget,tk.Label):widget.configure(wraplength=max(160,event.width-16))
                else:labels(widget)
        labels(footer)
    root.bind('<Configure>',resize,add='+')

    def tick():
        nonlocal last_map,photo,busy,last_cloud,last_camera
        for _ in range(60):
            panel.spin(1)
        navigation.poll()
        if object_search.active:object_search.poll()
        else:exploration.poll()
        search_status.set(object_search.text)
        nav_status.set(navigation.text)
        area=f' · 已观测 {exploration.area:.1f} ㎡' if exploration.initial_area is not None else ''
        explore_status.set(exploration.text+area)
        while not messages.empty():
            kind,text = messages.get_nowait()
            if kind == 'status':
                status.set(text)
            else:
                busy = False
                for button in buttons:
                    button.configure(state='normal')
        if not busy:
            buttons[0].configure(state='normal' if time.monotonic()-received.get('odom',0)<3 else 'disabled')
        cloud=frames.get('cloud3d')
        if cloud is not None and cloud is not last_cloud:
            try:
                if cloud.header.frame_id=='map':
                    names={f.name for f in cloud.fields}
                    if {'x','y','z','r','g','b','layer'}<=names:
                        fields=('x','y','z','r','g','b','layer')+ (('view_count',) if 'view_count' in names else ())
                        data=point_cloud2.read_points(cloud,field_names=fields,skip_nans=True)
                        points=np.column_stack([data[n] for n in ('x','y','z')])
                        colors=np.column_stack([data[n] for n in ('r','g','b')])
                        live3d.update(points,received['cloud3d'],id(cloud),colors,data['layer'],data['view_count'] if 'view_count' in fields else None)
                    else:
                        points=point_cloud2.read_points_numpy(cloud,field_names=('x','y','z'),skip_nans=True)
                        live3d.update(points,received['cloud3d'],id(cloud))
            except (ValueError,AssertionError):
                live3d.status.set('三维地图 · 格式无效')
            last_cloud=cloud
        message = frames.get('map')
        if message is not None and message.header.frame_id=='map' and id(message)!=live3d.grid_token:
            info=message.info
            grid=np.asarray(message.data,dtype=np.int16).reshape(info.height,info.width)
            live3d.update_grid((grid,(info.origin.position.x,info.origin.position.y),map_yaw(info),info.resolution),id(message))
        try:live3d.update_pose(pose())
        except TransformException:live3d.update_pose(None)
        poll_recognition()
        if camera_view.canvas.winfo_ismapped():
            annotated=frames.get('detected')
            at=received.get('detected',0.)
            if (recognition.get() and detector_process is not None and annotated is not None and
                    at>=detector_started and time.monotonic()-at<2.):
                # Show the detector's own annotated acquisition, never paint old
                # boxes over a different raw camera frame.
                key=('annotated',id(annotated))
                if key!=last_camera:
                    try:camera_view.update_camera(rgb_array(annotated),at,key,'识别中')
                    except ValueError:pass
                    last_camera=key
            elif camera_pair is not None:
                stamp,rgb,depth,at=camera_pair
                key=('raw',stamp)
                if key!=last_camera:
                    try:camera_view.update_camera(depth_camera_preview(rgb_array(rgb),depth_array(depth)),at,key)
                    except ValueError:pass
                    last_camera=key
        live3d.render()
        camera_view.render()
        if message is not None:
            if last_map is None:
                status.set('正在显示已有建图会话，可保存地图。' if process is None else '二维地图已就绪；缓慢移动补充三维观测。')
            width,height = canvas.winfo_width(),canvas.winfo_height()
            key = (id(message),width,height)
            if key != last_map and width>10 and height>10:
                data=np.asarray(message.data,dtype=np.int16).reshape(message.info.height,message.info.width)
                scale=min(width/message.info.width,height/message.info.height)
                w,h=max(1,int(message.info.width*scale)),max(1,int(message.info.height*scale))
                xi=np.minimum((np.arange(w)/scale).astype(int),message.info.width-1)
                yi=np.minimum((np.arange(h)/scale).astype(int),message.info.height-1)
                # The navigation grid is untouched; only its human-facing raster is aggregated.
                rgb=display_occupancy(data,message.info.resolution)[::-1][yi[:,None],xi]
                photo=tk.PhotoImage(data=f'P6\n{w} {h}\n255\n'.encode()+rgb.tobytes(),format='PPM')
                canvas.delete('all')
                canvas.create_image(width/2,height/2,image=photo)
                last_map=key
            canvas.delete('robot')
            try:
                x,y,yaw=pose()
                info=message.info
                scale=min(width/info.width,height/info.height)
                ox=(width-info.width*scale)/2
                oy=(height-info.height*scale)/2
                # OccupancyGrid from SLAM Toolbox has an axis-aligned origin.
                px,py=world_pixel(x,y,width,height,info)
                local_yaw=yaw-map_yaw(info)
                canvas.create_line(px,py,px+16*math.cos(local_yaw),py-16*math.sin(local_yaw),
                    fill='#1769aa',width=4,arrow='last',tags='robot')
                if navigation.result_pending and (not trajectory or math.hypot(x-trajectory[-1][0],y-trajectory[-1][1])>.025):
                    trajectory.append((x,y));trajectory[:]=trajectory[-2000:]
                position=f'估计位置 {x:.2f}, {y:.2f} 米'
            except TransformException:
                position='等待地图坐标'
            age=max(0.,node.get_clock().now().nanoseconds/1e9-received_sim['map'])
            detail.set((f'{message.info.resolution:g} 米/格 · {position}' if compact else
                        f'{message.info.width}×{message.info.height} 格 · {message.info.resolution:g} 米/格 · '+
                        f'{position} · 地图接收于 {age:.1f} 仿真秒前'))
            canvas.delete('navigation')
            for candidate in exploration.candidates:
                ex,ey=world_pixel(*candidate['target'][:2],width,height,message.info)
                canvas.create_oval(ex-3,ey-3,ex+3,ey+3,outline='#c47700',width=2,tags='navigation')
            for points,color in [([(p.pose.position.x,p.pose.position.y) for p in navigation.path.poses] if navigation.path else [],'#248c40'),(trajectory,'#00a8c8')]:
                pixels=[world_pixel(x,y,width,height,message.info) for x,y in points]
                if len(pixels)>1:canvas.create_line(*[value for point in pixels for value in point],fill=color,width=2,tags='navigation')
            try:
                x,y=exploration.target[:2] if exploration.active and exploration.target else (float(goal_values[0].get()),float(goal_values[1].get()))
                if not all(math.isfinite(v) for v in (x,y)):raise ValueError('Invalid display coordinate')
                px,py=world_pixel(x,y,width,height,message.info)
                canvas.create_oval(px-4,py-4,px+4,py+4,fill='#dc3d3d',outline='white',tags='navigation')
            except ValueError:pass
            if object_search.result is not None:
                try:
                    ox,oy=object_search.result['map_xyz'][:2]
                    px,py=world_pixel(ox,oy,width,height,message.info)
                    canvas.create_oval(px-6,py-6,px+6,py+6,fill='#a44dde',outline='white',tags='navigation')
                    canvas.create_text(px,py-13,text=object_search.result['label'],fill='#8236a0',tags='navigation')
                except ValueError:pass
        elif process is not None and process.poll() is not None:
            status.set('建图进程已退出，请查看 ~/.ros/slam.log；可重新开始。')
        if closing and not busy:
            if detector_process is not None:
                panel.after(100,tick)
                return
            if not navigation.stopped():
                panel.after(100,tick)
                return
            if process is not None and process.poll() is None:
                stop()
                panel.after(100,tick)
                return
            panel.finish()
            lock.close()
            return
        panel.after(100,tick)

    def close():
        nonlocal closing
        recognition.set(False);stop_recognition()
        object_search.stop('窗口关闭，寻找已停止。')
        exploration.close()
        stop_motion()
        navigation.close()
        if not busy and process is not None and process.poll() is None:
            stop()
        closing=True
    panel.actions={'mode':set_mode,'details':set_details}
    panel.after(100,tick)
    return panel.run(close)


if __name__ == '__main__':
    main()
