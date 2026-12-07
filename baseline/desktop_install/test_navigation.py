"""Coordinate and ownership regressions; physical tests use verify_navigation.py."""
import ast
import math
from pathlib import Path
import sys
import tempfile
import time
import types
import unittest
from unittest.mock import Mock,patch
# Resolve the desktop entry before adding guest tools with their legacy vm.py.
sys.path.insert(0,str(Path(__file__).resolve().parent))
import vm as desktop_vm
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'go2_jazzy'))
from navigation_core import CommandAuthority,ZERO,validate_goal,pixel_goal,world_pixel,remaining_path_known,fresh_timestamp


def grid(yaw=0.):
    q=types.SimpleNamespace(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2))
    info=types.SimpleNamespace(width=10,height=8,resolution=.1,
              origin=types.SimpleNamespace(position=types.SimpleNamespace(x=1.,y=-2.),orientation=q))
    return types.SimpleNamespace(info=info,data=[0]*80)


class Coordinates(unittest.TestCase):
    def test_rotated_map_roundtrip_and_validation(self):
        for angle in (0.,.7,-2.4):
            g=grid(angle)
            x=1+math.cos(angle)*.45-math.sin(angle)*.35
            y=-2+math.sin(angle)*.45+math.cos(angle)*.35
            p=world_pixel(x,y,800,400,g.info)
            w=pixel_goal(*p,800,400,g.info)
            self.assertAlmostEqual(w[0],x);self.assertAlmostEqual(w[1],y)
            self.assertAlmostEqual(validate_goal(x,y,7.,g)[2],7.-2*math.pi)
            for value in (-1,100):
                g.data[34]=value
                with self.assertRaises(ValueError):validate_goal(x,y,0.,g)
    def test_reject_invalid_or_outside(self):
        for p in [(100,100,0),(math.nan,0,0),(1,-2,math.inf)]:
            with self.assertRaises(ValueError):validate_goal(*p,grid())
        with self.assertRaises(ValueError):pixel_goal(0,0,800,400,grid().info)


class Authority(unittest.TestCase):
    def armed(self):
        a=CommandAuthority();self.assertTrue(a.arm(1,True,'a',0)[0]);return a
    def test_manual_finite_values_are_unbounded(self):
        a=CommandAuthority();v=(100.,-50.,0.,0.,0.,20.)
        a.manual(v,1);self.assertEqual(a.output(1.1),v)
        self.assertEqual(a.output(1.51),ZERO)
    def test_reservation_cannot_move_and_stale_packets_cannot_activate(self):
        a=self.armed();a.navigation((1.,0,0,0,0,0),1.1,20.)
        self.assertEqual(a.output(1.1),ZERO)
        self.assertTrue(a.activate('a',1,1.2,20.))
        a.navigation((1.,0,0,0,0,0),1.3,20.)
        self.assertEqual(a.output(1.3),ZERO)
        a.navigation((.1,0,0,0,0,0),1.4,20.01)
        self.assertEqual(a.output(1.4)[0],.1)
    def test_manual_during_planning_invalidates_old_intent(self):
        a=CommandAuthority();generation=a.generation;a.manual(ZERO,1)
        self.assertFalse(a.arm(2,True,'old',generation)[0])
    def test_owner_release_does_not_overwrite_manual_or_new_owner(self):
        a=self.armed();a.manual((.3,0,0,0,0,0),2)
        self.assertFalse(a.release('a',1));self.assertEqual(a.output(2.1)[0],.3)
        self.assertTrue(a.arm(3,True,'b',a.generation)[0])
        self.assertFalse(a.release('a',1));self.assertEqual(a.owner,'b')
    def test_no_concurrent_reservation(self):
        a=self.armed();self.assertFalse(a.arm(1.1,True,'b',a.generation)[0])
    def test_lease_loss_disarms_and_delayed_heartbeat_cannot_resume(self):
        a=self.armed();a.activate('a',1,1,10);a.navigation((.1,0,0,0,0,0),1.8,11)
        self.assertEqual(a.output(2.01),ZERO);self.assertEqual(a.mode,'stopped')
        a.heartbeat('a',1,2.1);a.navigation((.1,0,0,0,0,0),2.1,12)
        self.assertEqual(a.output(2.2),ZERO)
    def test_sensor_loss_disarms_not_pause(self):
        a=self.armed();self.assertEqual(a.output(1.1,nav_healthy=False),ZERO)
        self.assertEqual(a.output(1.2),ZERO);self.assertEqual(a.mode,'stopped')
    def test_command_timeout_disarms(self):
        a=self.armed();a.activate('a',1,1,10)
        a.navigation((.1,0,0,0,0,0),1.2,11);a.heartbeat('a',1,2.)
        self.assertEqual(a.output(2.),ZERO);self.assertEqual(a.mode,'stopped')
    def test_nonfinite_navigation_stops(self):
        a=self.armed();a.activate('a',1,1,10)
        a.navigation((math.nan,0,0,0,0,0),1.2,11)
        self.assertEqual(a.mode,'stopped')


class SimulationPause(unittest.TestCase):
    def paused(self):
        a=CommandAuthority();a.observe_clock(10.,1.)
        self.assertTrue(a.arm(1.,True,'a',0)[0]);a.activate('a',1,1.,10.)
        a.navigation((.1,0,0,0,0,0),1.1,10.1);a.observe_clock(10.2,1.2)
        a.heartbeat('a',1,1.8)
        self.assertEqual(a.output(1.91),ZERO);self.assertEqual(a.mode,'paused')
        self.assertEqual(a.nav_values,ZERO);self.assertIsNone(a.nav_time)
        return a
    def test_only_new_frame_after_short_pause_can_resume(self):
        a=self.paused();a.observe_clock(10.25,2.)
        a.navigation((.9,0,0,0,0,0),2.01,10.2)
        self.assertEqual(a.output(2.02),ZERO);self.assertEqual(a.mode,'paused')
        a.navigation((.1,0,0,0,0,0),2.05,10.25)
        self.assertEqual(a.output(2.06)[0],.1)
    def test_clock_and_heartbeat_alone_cannot_resume(self):
        a=self.paused();a.observe_clock(10.25,2.);a.heartbeat('a',1,2.1)
        self.assertEqual(a.output(2.2),ZERO);self.assertEqual(a.mode,'paused')
    def test_late_frame_cannot_skip_resume_deadline(self):
        a=self.paused();a.observe_clock(10.25,2.);a.observe_clock(10.3,2.2)
        a.observe_clock(10.4,2.4);a.observe_clock(10.5,2.6);a.heartbeat('a',1,2.7)
        a.navigation((.1,0,0,0,0,0),2.8,10.5)
        self.assertEqual(a.mode,'stopped');self.assertIn('恢复后',a.reason)
    def test_late_clock_tick_does_not_erase_expired_clock(self):
        a=self.paused();a.heartbeat('a',1,3.2);a.observe_clock(10.3,3.3)
        a.navigation((.1,0,0,0,0,0),3.31,10.3)
        self.assertEqual(a.mode,'stopped');self.assertEqual(a.output(3.32),ZERO)
    def test_manual_and_old_release_fence_remain_active_while_paused(self):
        a=self.paused();a.manual((.2,0,0,0,0,0),2.)
        self.assertFalse(a.release('a',1));a.observe_clock(10.3,2.1)
        a.navigation((.9,0,0,0,0,0),2.15,10.3)
        self.assertEqual(a.output(2.2)[0],.2)
    def test_health_loss_or_owner_release_while_paused_is_permanent(self):
        a=self.paused();a.observe_clock(10.3,2.)
        a.navigation((.1,0,0,0,0,0),2.05,10.3,healthy=False)
        self.assertEqual(a.mode,'stopped')
        a=self.paused();self.assertTrue(a.release('a',1));self.assertEqual(a.mode,'stopped')
    def test_normal_clock_command_loss_is_not_a_pause(self):
        a=CommandAuthority();a.observe_clock(10.,1.);a.arm(1.,True,'a',0);a.activate('a',1,1.,10.)
        a.navigation((.1,0,0,0,0,0),1.1,10.1)
        for now in (1.2,1.4,1.6,1.8,1.9):a.observe_clock(10.+now-1.,now)
        a.heartbeat('a',1,1.8);self.assertEqual(a.output(1.91),ZERO);self.assertEqual(a.mode,'stopped')
    def test_unrelated_later_clock_gap_cannot_excuse_old_command_loss(self):
        a=CommandAuthority();a.observe_clock(10.,1.);a.arm(1.,True,'a',0);a.activate('a',1,1.,10.)
        a.navigation((.1,0,0,0,0,0),1.1,10.1)
        for now in (1.2,1.4,1.6,1.8,2.):a.observe_clock(10.+now-1.,now)
        a.heartbeat('a',1,2.7);self.assertEqual(a.output(2.8),ZERO);self.assertEqual(a.mode,'stopped')

    def test_duplicate_frame_does_not_renew_the_motion_deadline(self):
        a=CommandAuthority();a.observe_clock(10.,1.);a.arm(1.,True,'a',0);a.activate('a',1,1.,10.)
        a.navigation((.1,0,0,0,0,0),1.1,10.1);a.observe_clock(10.2,1.2)
        a.navigation((.1,0,0,0,0,0),1.8,10.1);a.heartbeat('a',1,1.8)
        self.assertEqual(a.nav_time,1.1);self.assertEqual(a.output(1.91),ZERO)
        self.assertEqual(a.mode,'paused')


class CancelledFuture:
    def cancelled(self):return True
    def result(self):return None


class AsyncCancellation(unittest.TestCase):
    def setUp(self):
        source=Path(__file__).resolve().parents[1]/'go2_jazzy/navigation_session.py'
        tree=ast.parse(source.read_text(encoding='utf-8'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef))
        space={'time':time,'validate_goal':validate_goal,'remaining_path_known':remaining_path_known,'fresh_timestamp':fresh_timestamp};exec(compile(ast.Module(body=[cls],type_ignores=[]),str(source),'exec'),space)
        self.kind=space['NavigationSession']
    def test_costmap_age_uses_physical_simulation_time_across_hosts(self):
        session=self.kind.__new__(self.kind)
        stamp=types.SimpleNamespace(sec=9,nanosec=0)
        session.global_costmap=types.SimpleNamespace(header=types.SimpleNamespace(stamp=stamp))
        session.node=Mock();session.node.get_clock.return_value.now.return_value.nanoseconds=10_000_000_000
        session.costmap_received=time.monotonic()-20
        self.assertTrue(session.costmap_fresh())
        stamp.sec=8;self.assertFalse(session.costmap_fresh())
        stamp.sec=11;self.assertFalse(session.costmap_fresh())
        session.global_costmap=None;self.assertFalse(session.costmap_fresh())

    def test_cancelled_rclpy_future_is_none(self):
        self.assertIsNone(self.kind.response(CancelledFuture()))

    def test_active_target_is_cancelled_when_live_map_becomes_unknown_or_occupied(self):
        for value in (-1,100):
            session=self.kind.__new__(self.kind);session.phase='moving';session.target=(1.35,-1.65,0.);session.fail=Mock()
            session.path=None;session.current_pose=None
            g=grid();g.header=types.SimpleNamespace(frame_id='map')
            session.map_updated(g);session.fail.assert_not_called()
            g.data[3*g.info.width+3]=value;session.map_updated(g);session.fail.assert_called_once()

    def test_inactive_old_target_does_not_cancel_another_mission(self):
        session=self.kind.__new__(self.kind);session.phase='cancelled';session.target=(1.35,-1.65,0.);session.fail=Mock()
        g=grid();g.header=types.SimpleNamespace(frame_id='invalid');session.map_updated(g);session.fail.assert_not_called()

    def test_retained_route_unknown_middle_stops_even_when_goal_is_free(self):
        session=self.kind.__new__(self.kind);session.phase='moving';session.target=(1.85,-1.65,0.);session.fail=Mock()
        session.current_pose=(1.55,-1.65)
        points=[types.SimpleNamespace(pose=types.SimpleNamespace(position=types.SimpleNamespace(x=x,y=-1.65))) for x in (1.15,1.25,1.35,1.45,1.55,1.65,1.75,1.85)]
        session.path=types.SimpleNamespace(poses=points)
        g=grid();g.header=types.SimpleNamespace(frame_id='map')
        g.data[3*g.info.width+2]=-1  # Already behind the robot is not a remaining route.
        session.map_updated(g);session.fail.assert_not_called()
        g.data[3*g.info.width+6]=-1
        self.assertEqual(g.data[3*g.info.width+8],0)
        session.map_updated(g);session.fail.assert_called_once()
    def test_cancelled_acceptance_does_not_crash_or_arm(self):
        session=self.kind.__new__(self.kind);session.epoch=2;session.closed=False
        session.pending_goals=set();session.fail=Mock();session.observe_result=Mock()
        future=CancelledFuture();future.add_done_callback=lambda callback:callback(future)
        client=Mock();client.send_goal_async.return_value=future
        session.request_goal(client,object(),object(),2,planning=True)
        session.fail.assert_called_once();session.observe_result.assert_not_called()
        self.assertFalse(session.pending_goals)
    def test_cancelled_old_request_does_not_change_new_session(self):
        session=self.kind.__new__(self.kind);session.epoch=3;session.closed=False
        session.pending_goals=set();session.fail=Mock();session.observe_result=Mock()
        future=CancelledFuture();future.add_done_callback=lambda callback:callback(future)
        client=Mock();client.send_goal_async.return_value=future
        session.request_goal(client,object(),object(),2,planning=True)
        session.fail.assert_not_called();session.observe_result.assert_not_called()

    def test_unacknowledged_goal_is_not_forgotten_after_cancel_timeout(self):
        session=self.kind.__new__(self.kind)
        session.closed=False;session.process=None;session.owner_file=None;session.process_owned=False;session.cancelled_at=time.monotonic()-11
        goal=Mock();session.pending_goals={goal}
        session.pending_arms=set();session.pending_results=set();session.barrier=set()
        session.generation=None;session.state_futures={};session.last_query=time.monotonic()
        session.phase='cancelled';session.states={}
        session.poll()
        goal.cancel.assert_not_called();self.assertIn(goal,session.pending_goals)
    def test_no_second_send_while_reserved_and_waiting_for_clock(self):
        session=self.kind.__new__(self.kind)
        session.closed=False;session.generation=12;session.phase='draining'
        self.assertFalse(session.send((1.,0.,0.)))

    def test_failed_external_launcher_is_not_server_exit_evidence(self):
        session=self.kind.__new__(self.kind)
        session.closed=True;session.process=Mock();session.process.poll.return_value=1
        session.owner_file=None;session.process_owned=False;session.cancelled_at=time.monotonic()-11
        future=Mock();session.pending_goals={future}
        session.pending_arms=set();session.pending_results=set();session.barrier=set()
        session.poll();future.cancel.assert_not_called();self.assertIn(future,session.pending_goals)
    def test_confirmed_owned_server_exit_allows_shutdown_cleanup(self):
        session=self.kind.__new__(self.kind)
        session.closed=True;session.process=Mock();session.process.poll.return_value=0
        session.owner_file=None;session.process_owned=True;session.cancelled_at=time.monotonic()
        future=Mock();session.pending_goals={future}
        session.pending_arms=set();session.pending_results=set();session.barrier=set()
        session.poll();future.cancel.assert_called_once();self.assertFalse(session.pending_goals)

    def test_stale_lifecycle_response_cannot_keep_navigation_ready(self):
        session=self.kind.__new__(self.kind);session.states={'planner':object()}
        session.lifecycle={'planner':3};session.lifecycle_received={'planner':time.monotonic()-5}
        self.assertFalse(session.active())
    def test_lost_state_query_is_bounded_and_retriable(self):
        session=self.kind.__new__(self.kind)
        session.closed=False;session.process=None;session.owner_file=None;session.process_owned=False
        session.cancelled_at=None;session.generation=None;session.last_query=time.monotonic();session.phase='cancelled'
        future=Mock();future.done.return_value=False;client=Mock()
        session.state_futures={'planner':future};session.state_requested={'planner':time.monotonic()-4}
        session.states={'planner':client};session.lifecycle={'planner':3}
        session.poll();client.remove_pending_request.assert_called_once_with(future)
        future.cancel.assert_called_once();self.assertNotIn('planner',session.state_futures)
        self.assertEqual(session.lifecycle['planner'],0)


class ProcessOwnership(unittest.TestCase):
    def test_only_descendants_of_explicit_roots_are_owned(self):
        from process_lifecycle import descendants
        processes={1:{'parent':0},2:{'parent':1},3:{'parent':2},4:{'parent':0}}
        self.assertEqual(descendants(processes,{1}),{1,2,3})
    def test_reused_pid_and_unrelated_sibling_are_never_signalled(self):
        import process_lifecycle as lifecycle
        processes={1:{'start':'old'},2:{'start':'ours'},3:{'start':'unrelated'}}
        active={2};signals=[]
        def kill(pid,kind):
            signals.append((pid,kind))
            if kind==lifecycle.signal.SIGTERM:active.discard(pid)
        with patch.object(lifecycle.signal,'SIGKILL',9,create=True),patch.object(lifecycle,'same_process',side_effect=lambda pid,item:pid in active),patch.object(lifecycle.os,'kill',side_effect=kill):
            lifecycle.stop_processes(processes,{1,2},grace=0)
        self.assertEqual(signals,[(2,lifecycle.signal.SIGINT),(2,lifecycle.signal.SIGTERM)])

    def test_same_starttime_changed_command_fails_closed(self):
        import process_lifecycle as lifecycle
        with tempfile.TemporaryDirectory() as temporary:
            root=Path(temporary);process=root/'42';process.mkdir()
            (process/'stat').write_text('42 (owned) '+' '.join(['S','1']+['0']*17+['123']))
            (process/'cmdline').write_bytes(b'changed'+bytes([0]))
            with patch.object(lifecycle,'Path',return_value=root):
                with self.assertRaises(RuntimeError):lifecycle.same_process(42,{'start':'123','args':[b'original',b'']})
                self.assertFalse(lifecycle.same_process(42,{'start':'old','args':[b'original',b'']}))
    def test_gui_and_world_paths_must_be_exact_tokens(self):
        from process_lifecycle import project_gazebo
        world='/home/robot/world.sdf';gui='/home/robot/bin/walking.gui.config'
        self.assertTrue(project_gazebo([('gz sim -g --gui-config '+gui).encode()],world,gui))
        self.assertFalse(project_gazebo([('gz sim -g --gui-config '+gui+'.backup').encode()],world,gui))
        self.assertFalse(project_gazebo([('gz sim '+world+'.backup -s').encode()],world,gui))
        self.assertFalse(project_gazebo([b'other-program',world.encode()],world,gui))


class ServiceDiscoveryProfile(unittest.TestCase):
    def test_only_service_response_wait_is_changed(self):
        import xml.etree.ElementTree as ET
        root=ET.parse(Path(__file__).resolve().parents[1]/'go2_jazzy/vendor/unitree_go2_sim/config/ros_services.xml').getroot()
        ns={'d':'http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles'}
        profiles=root.find('d:profiles',ns);self.assertEqual(len(profiles),1)
        profile=profiles[0];self.assertEqual(profile.attrib,{'profile_name':'service'})
        self.assertEqual(profile.find('d:qos/d:reliability/d:max_blocking_time/d:sec',ns).text,'2')
        self.assertIsNone(profile.find('d:qos/d:publishMode',ns))


class DirectKernel(unittest.TestCase):
    def test_explicit_complete_arguments_only_default_unchanged(self):
        config=dict(runtime='C:/temp/robotdog',disk='C:/temp/d.qcow2',seed='C:/temp/s.iso',qemu='qemu',cpus=8,memory_mib=12288,ssh_port=2265,qmp_port=2266,display='sdl')
        original=desktop_vm.command_line(config);self.assertNotIn('-kernel',original)
        with self.assertRaises(ValueError):desktop_vm.command_line(dict(config,guest_kernel='missing'))
        with tempfile.TemporaryDirectory() as temporary:
            kernel=Path(temporary)/'vmlinuz';initrd=Path(temporary)/'initrd'
            kernel.touch();initrd.touch()
            args=desktop_vm.command_line(dict(config,guest_kernel=str(kernel),guest_initrd=str(initrd),guest_kernel_append='root=LABEL=cloudimg-rootfs nousershstk'))
            self.assertEqual(args[:-6],original);self.assertEqual(args[-6:],['-kernel',str(kernel),'-initrd',str(initrd),'-append','root=LABEL=cloudimg-rootfs nousershstk'])


class MeasuredCollisionCloud(unittest.TestCase):
    def setUp(self):
        import copy
        import numpy as np
        from sensor_measurements import body_points
        from navigation_core import SELF_X,SELF_Y
        self.np=np;self.N=types.SimpleNamespace
        class MissingTransform(Exception):pass
        self.error=MissingTransform
        source=Path(__file__).resolve().parents[1]/'go2_jazzy/navigation_cloud.py'
        tree=ast.parse(source.read_text(encoding='utf-8'));cls=next(x for x in tree.body if isinstance(x,ast.ClassDef))
        pc=self.N(read_points_numpy=lambda m,**kwargs:np.asarray(m.points),
                  create_cloud_xyz32=lambda h,p:self.N(header=h,points=p))
        namespace={'copy':copy,'np':np,'body_points':body_points,'SELF_X':SELF_X,'SELF_Y':SELF_Y,
                   'TransformException':MissingTransform,'point_cloud2':pc,
                   'rclpy':self.N(time=self.N(Time=self.N(from_msg=lambda stamp:stamp)))}
        exec(compile(ast.Module(body=[cls],type_ignores=[]),str(source),'exec'),namespace)
        self.buffer=Mock();self.body=Mock();self.collision=Mock();self.ready=False;self.calls=[]
        def transform(target,source,stamp):
            self.calls.append((target,source,stamp))
            if target=='odom' and not self.ready:raise MissingTransform()
            yaw=math.pi/2 if target=='odom' else 0.
            t=self.N(x=1. if target=='odom' else 0.,y=2. if target=='odom' else 0.,z=0.)
            q=self.N(x=0.,y=0.,z=math.sin(yaw/2),w=math.cos(yaw/2))
            return self.N(transform=self.N(translation=t,rotation=q))
        self.buffer.lookup_transform.side_effect=transform
        self.projector=namespace['CloudProjector'](self.buffer,self.body,self.collision)
    def measurement(self,sec=3):
        return self.N(header=self.N(frame_id='lidar_l1_link',stamp=self.N(sec=sec,nanosec=17)),
                      points=[[1.,0.,.2],[0.,0.,.2],[2.,0.,.8],[float('nan'),0.,.3]])
    def test_late_measured_tf_retries_without_changing_stamp_or_costmap_frame(self):
        data=self.measurement();self.projector.receive(data)
        self.body.publish.assert_not_called();self.collision.publish.assert_not_called()
        self.assertIs(self.projector.pending,data)
        self.ready=True;self.projector.flush()
        body=self.body.publish.call_args.args[0];fixed=self.collision.publish.call_args.args[0]
        self.assertEqual(body.header.frame_id,'base_footprint');self.assertEqual(fixed.header.frame_id,'odom')
        self.assertEqual(fixed.header.stamp,data.header.stamp);self.assertEqual(body.header.stamp,data.header.stamp)
        self.np.testing.assert_allclose(body.points,[[1.,0.,.2]],atol=1e-7)
        self.np.testing.assert_allclose(fixed.points,[[1.,3.,.2]],atol=1e-7)
        self.assertTrue(all(stamp is data.header.stamp for _,_,stamp in self.calls))
        self.projector.flush();self.assertEqual(self.collision.publish.call_count,1)
    def test_collision_only_projection_does_not_change_costmap_cloud(self):
        self.ready=True;self.projector.body_publisher=None;self.projector.receive(self.measurement())
        self.body.publish.assert_not_called();self.collision.publish.assert_called_once()
        self.assertEqual(self.collision.publish.call_args.args[0].header.frame_id,'odom')

    def test_only_latest_received_measurement_is_retained_while_tf_missing(self):
        self.projector.receive(self.measurement(3));new=self.measurement(4);self.projector.receive(new)
        self.assertIs(self.projector.pending,new);self.ready=True;self.projector.flush()
        self.assertEqual(self.collision.publish.call_args.args[0].header.stamp.sec,4)
        self.assertEqual(self.body.publish.call_count,1)
    def test_malformed_measurement_does_not_publish_or_retry_forever(self):
        self.ready=True;data=self.measurement();data.points=[1.,2.];self.projector.receive(data)
        self.assertIsNone(self.projector.pending);self.body.publish.assert_not_called()

    def test_all_invalid_or_missing_rays_do_not_renew_collision_health(self):
        self.ready=True
        for points in ([],[[float('nan')]*3],[[float('inf'),0.,.2]]):
            data=self.measurement();data.points=points;self.projector.receive(data)
            self.assertIsNone(self.projector.pending)
        self.body.publish.assert_not_called();self.collision.publish.assert_not_called()

    def test_valid_rays_outside_obstacle_height_can_publish_measured_empty_cloud(self):
        self.ready=True;data=self.measurement();data.points=[[1.,0.,.05],[1.,0.,1.]]
        self.projector.receive(data)
        self.assertEqual(self.body.publish.call_count,1)
        self.assertEqual(self.collision.publish.call_args.args[0].points.shape,(0,3))


if __name__=='__main__':unittest.main()
