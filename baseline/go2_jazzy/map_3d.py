#!/usr/bin/env python3
"""Measured 3-D surface map in the existing SLAM map frame.

Planar SLAM localizes measured endpoints; no simulator geometry, guessed surfaces,
or independent six-DoF graph optimization is used.
"""
import argparse
from collections import OrderedDict
import datetime
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener, TransformException
from sensor_measurements import depth_points, body_points
from yolo_runtime import rgb_array
from map_3d_core import VoxelSurface, LayeredSurface, FocusSurface, save_ply


def stamp_ns(message):
    return message.header.stamp.sec*1000000000+message.header.stamp.nanosec


def colored_cloud(header,points,colors,layers,view_counts):
    # Explicit color channels and measured layer identity; XYZ remains compatible.
    dtype=[('x','<f4'),('y','<f4'),('z','<f4'),('r','u1'),('g','u1'),('b','u1'),('layer','u1'),('view_count','u1')]
    records=np.empty(len(points),dtype=dtype)
    fields=[]
    for i,name in enumerate(('x','y','z')):
        records[name]=points[:,i]
        fields.append(PointField(name=name,offset=4*i,datatype=PointField.FLOAT32,count=1))
    for i,name in enumerate(('r','g','b','layer','view_count')):
        records[name]=colors[:,i] if i<3 else (layers if i==3 else view_counts)
        fields.append(PointField(name=name,offset=12+i,datatype=PointField.UINT8,count=1))
    return point_cloud2.create_cloud(header,fields,records)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--mode",choices=("uniform","layered","focus"),default="focus")
    args=parser.parse_args()
    rclpy.init()
    node=rclpy.create_node('robotdog_surface_map_3d',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
    buffer=Buffer(node=node);listener=TransformListener(buffer,node)
    pub=node.create_publisher(PointCloud2,'/robotdog/map_3d',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    root=Path.home()/'.local/share/robotdog/maps3d'/datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f');root.mkdir(parents=True)
    focus_mode=args.mode=="focus"
    surface=FocusSurface() if focus_mode else (LayeredSurface() if args.mode=="layered" else VoxelSurface())
    pending={};calibration={};last={};rgb_frames=OrderedDict();counts={'lidar':0,'depth':0}
    dropped=0;last_save=0.;last_stamp=None;last_focus_wall=0.;matched_rgb=0;unmatched_rgb=0
    def receive(kind,msg):
        stamp=stamp_ns(msg)/1e9
        if stamp<=0 or stamp-last.get(kind,-math.inf)<.45:return
        pending[kind]=(msg,time.monotonic())
    def receive_rgb(msg):
        rgb_frames[stamp_ns(msg)]=msg
        while len(rgb_frames)>6:rgb_frames.popitem(last=False)
    def flush():
        nonlocal dropped,last_stamp,last_save,last_focus_wall,matched_rgb,unmatched_rgb
        now=time.monotonic()
        for kind,(msg,received) in list(pending.items()):
            stamp=rclpy.time.Time.from_msg(msg.header.stamp)
            colors=None
            rgb=None
            if focus_mode and kind=='depth':
                rgb=rgb_frames.get(stamp_ns(msg))
                if rgb is None and now-received<.45:continue
            try:
                tf=buffer.lookup_transform('map',msg.header.frame_id,stamp)
                body=buffer.lookup_transform('base_link',msg.header.frame_id,stamp)
                if kind=='lidar':
                    points=point_cloud2.read_points_numpy(msg,field_names=('x','y','z'),skip_nans=True).reshape(-1,3)
                else:
                    if 'camera' not in calibration:
                        if now-received>3:pending.pop(kind,None);dropped+=1
                        continue
                    if focus_mode:
                        stride=max(1,math.ceil(math.sqrt(msg.width*msg.height/100000)))
                        points,rows,cols=depth_points(msg,calibration['camera'],stride=stride,return_pixels=True)
                        if rgb is not None and rgb.header.frame_id==msg.header.frame_id and (rgb.width,rgb.height)==(msg.width,msg.height):
                            try:colors=rgb_array(rgb)[rows,cols]
                            except ValueError:colors=None
                    else:points=depth_points(msg,calibration['camera'],stride=3)
                valid=np.isfinite(points).all(axis=1)
                points=points[valid]
                if colors is not None:colors=colors[valid]
                near=body_points(points,body.transform)
                # Remove robot self-returns, retaining floor and nearby surfaces.
                keep=(np.isfinite(near).all(axis=1)&((np.abs(near[:,0])>.43)|(np.abs(near[:,1])>.24)|(near[:,2]>.35)|(near[:,2]<-.40)))
                p=body_points(points[keep],tf.transform)
                if focus_mode:
                    surface.add(p)
                    if kind=='depth':
                        origin=tf.transform.translation
                        surface.record_camera_views(p,[origin.x,origin.y,origin.z])
                        in_focus=np.linalg.norm(points[keep],axis=1)<=surface.detail_range
                        surface.replace_focus(p[in_focus],colors[keep][in_focus] if colors is not None else None)
                        last_focus_wall=now
                        if surface.color_matched:matched_rgb+=1
                        else:unmatched_rgb+=1
                else:
                    detail=(np.linalg.norm(points[keep],axis=1)<=2.5) if kind=="depth" else None
                    surface.add(p,detail)
                counts[kind]+=1;last[kind]=stamp.nanoseconds/1e9;last_stamp=msg.header.stamp;pending.pop(kind,None)
            except TransformException:
                if now-received>3:pending.pop(kind,None);dropped+=1
            except (ValueError,np.linalg.LinAlgError):
                pending.pop(kind,None);dropped+=1
        if focus_mode and now-last_focus_wall>8:surface.clear_focus()
        if last_stamp is not None and now-last_save>=5:
            header=Header(stamp=last_stamp,frame_id='map')
            if focus_mode:
                points,colors,layers=surface.merged()
                pub.publish(colored_cloud(header,points,colors,layers,surface.camera_view_counts(points)))
                save_ply(root/'surface.ply',points,colors)
                save_ply(root/'focus.ply',surface.focus,surface.colors)
                coarse=surface.coarse.points()
                save_ply(root/'coarse.ply',coarse,np.tile(surface.background_color,(len(coarse),1)))
            else:
                points=surface.points()
                pub.publish(point_cloud2.create_cloud_xyz32(header,points))
                save_ply(root/'surface.ply',points)
            state={'frame':'map','resolution_m':surface.resolution,'mode':args.mode,'vertices':len(points),'accepted_frames':counts,'dropped_frames':dropped,'source':'D455 depth + L1 multibeam lidar, stamped estimated TF','scope':'measured surface; no free-space inference or retroactive loop correction'}
            if focus_mode:
                state.update(surface.statistics())
                state.update(surface.view_statistics())
                state.update({'matched_rgb_frames':matched_rgb,'unmatched_rgb_frames':unmatched_rgb,'focus_age_wall_s':round(now-last_focus_wall,2) if last_focus_wall else None})
            elif args.mode=='layered':
                state.update(surface.statistics())
                save_ply(root/'coarse.ply',surface.coarse.points());save_ply(root/'detail.ply',surface.detail.points())
            tmp=root/'status.tmp';tmp.write_text(json.dumps(state,ensure_ascii=False,indent=2));tmp.replace(root/'status.json');last_save=now
    node.create_subscription(CameraInfo,'/d455/camera_info',lambda m:calibration.update(camera=m),qos_profile_sensor_data)
    node.create_subscription(Image,'/d455/depth_image',lambda m:receive('depth',m),qos_profile_sensor_data)
    node.create_subscription(PointCloud2,'/unitree_lidar/points',lambda m:receive('lidar',m),qos_profile_sensor_data)
    if focus_mode:node.create_subscription(Image,'/d455/image',receive_rgb,qos_profile_sensor_data)
    wall=Clock(clock_type=ClockType.STEADY_TIME);node.create_timer(.15,flush,clock=wall)
    node.get_logger().info('3D surface session: '+str(root))
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
