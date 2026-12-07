#!/usr/bin/env python3
"""Measured clouds for costmaps and temporally compensated collision checking."""
import copy
import os
os.environ['ROS_DOMAIN_ID']='42'
import numpy as np
import rclpy
from rclpy.clock import Clock,ClockType
from sensor_msgs.msg import PointCloud2,Image,CameraInfo
from sensor_msgs_py import point_cloud2
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer,TransformListener,TransformException
from sensor_measurements import body_points,depth_points
from navigation_core import SELF_X,SELF_Y


class CloudProjector:
    def __init__(self,buffer,body_publisher,collision_publisher):
        self.buffer=buffer;self.body_publisher=body_publisher;self.collision_publisher=collision_publisher
        self.pending=None

    def receive(self,data):
        # Keep one received measurement, never a growing queue of old scans.
        self.pending=data;self.flush()

    def flush(self):
        data=self.pending
        if data is None:return
        try:
            stamp=rclpy.time.Time.from_msg(data.header.stamp)
            sensor_to_body=self.buffer.lookup_transform('base_footprint',data.header.frame_id,stamp)
            body_to_odom=self.buffer.lookup_transform('odom','base_footprint',stamp)
            points=point_cloud2.read_points_numpy(data,field_names=('x','y','z'),skip_nans=True).reshape(-1,3)
            points=points[np.isfinite(points).all(axis=1)]
            if not len(points):
                # All-invalid/no measured rays cannot renew collision-source
                # health as a fresh empty/free cloud. Valid measured points
                # filtered by height/self masking below may still yield empty.
                self.pending=None;return
            points=body_points(points,sensor_to_body.transform)
            keep=((points[:,2]>=.12)&(points[:,2]<=.65)&(np.linalg.norm(points[:,:2],axis=1)<=15)&
                  ((np.abs(points[:,0])>SELF_X)|(np.abs(points[:,1])>SELF_Y)))
            points=points[keep]
            body_header=copy.deepcopy(data.header);body_header.frame_id='base_footprint'
            odom_header=copy.deepcopy(data.header);odom_header.frame_id='odom'
            fixed=body_points(points,body_to_odom.transform)
        except TransformException:
            # Retry this measurement when its actual TF arrives. No retiming,
            # latest-pose substitution or fabricated free points are allowed.
            return
        except ValueError:
            self.pending=None;return
        self.pending=None
        if self.body_publisher is not None:
            self.body_publisher.publish(point_cloud2.create_cloud_xyz32(body_header,points.astype(np.float32)))
        self.collision_publisher.publish(point_cloud2.create_cloud_xyz32(odom_header,fixed.astype(np.float32)))


def main():
    rclpy.init()
    node=rclpy.create_node('robotdog_navigation_cloud',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
    buffer=Buffer(node=node);listener=TransformListener(buffer,node)
    body=node.create_publisher(PointCloud2,'/navigation/obstacles',qos_profile_sensor_data)
    collision=node.create_publisher(PointCloud2,'/navigation/collision_obstacles',qos_profile_sensor_data)
    projector=CloudProjector(buffer,body,collision)
    near=node.create_publisher(PointCloud2,'/navigation/depth_obstacles',qos_profile_sensor_data)
    depth_projector=CloudProjector(buffer,None,near)
    calibration={}
    def receive_depth(data):
        if 'camera' not in calibration:return
        try:
            points=depth_points(data,calibration['camera'])
            measured=point_cloud2.create_cloud_xyz32(copy.deepcopy(data.header),points.astype(np.float32))
            depth_projector.receive(measured)
        except (ValueError,np.linalg.LinAlgError):
            depth_projector.pending=None  # No fabricated empty/free cloud for missing depth.
    node.create_subscription(CameraInfo,'/d455/camera_info',lambda m:calibration.update(camera=m),qos_profile_sensor_data)
    node.create_subscription(Image,'/d455/depth_image',receive_depth,qos_profile_sensor_data)
    node.create_subscription(PointCloud2,'/unitree_lidar/points',projector.receive,qos_profile_sensor_data)
    wall=Clock(clock_type=ClockType.STEADY_TIME)
    node.create_timer(.02,lambda:(projector.flush(),depth_projector.flush()),clock=wall)
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
