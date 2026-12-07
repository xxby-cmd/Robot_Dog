#!/usr/bin/env python3
"""Real frontier choices, Nav2 results, physical body motion and measured map gain."""
import argparse
import csv
import datetime
import json
import math
from pathlib import Path
import time
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
from verify_navigation import Verification
from exploration_core import known_area,positive,search_frontiers,visible_unknown_cells
from navigation_core import world_to_cell
from exploration_session import ExplorationSession


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--radius',type=positive,default=6.)
    parser.add_argument('--goals',type=int,default=2)
    parser.add_argument('--timeout',type=positive,default=900.)
    parser.add_argument('--interrupt',choices=['manual','cancel','session-loss'])
    parser.add_argument('--output',type=Path)
    parser.add_argument('--compare',action='store_true',help='Compare policies on one frozen real map and costmap before motion')
    args=parser.parse_args()
    if args.goals<1:parser.error('--goals must be positive')
    output=args.output or Path.home()/'.local/share/robotdog/exploration-tests'/datetime.datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    output.mkdir(parents=True,exist_ok=False)
    rclpy.init();node=Verification()
    node.create_subscription(LaserScan,'/slam/scan',lambda m:node.remember('scan',m),qos_profile_sensor_data)
    def snapshot():
        if any(time.monotonic()-node.received.get(k,0)>limit for k,limit in [('map',10),('scan',3),('odom',3)]):
            raise RuntimeError('Fresh map, scan, odometry required')
        try:return node.latest['map'],node.map_pose()
        except Exception as error:raise RuntimeError('Map localization required') from error
    explorer=ExplorationSession(node.session,snapshot)
    report={'status':'FAIL','truth_role':'evaluation only; never used for target selection or control','interrupt':args.interrupt}
    try:
        node.ready(120);grid,pose=snapshot()
        if args.compare:
            deadline=time.monotonic()+20
            while not node.session.costmap_fresh() and time.monotonic()<deadline:node.pump()
            if not node.session.costmap_fresh():raise RuntimeError('Actual global costmap not ready for comparison')
            grid,pose=snapshot();costmap=node.session.global_costmap
            raw=np.asarray(grid.data,dtype=np.int16).reshape(grid.info.height,grid.info.width)
            np.save(output/'frozen-map.npy',raw)
            np.save(output/'frozen-costmap.npy',np.asarray(costmap.data,dtype=np.int16).reshape(costmap.info.height,costmap.info.width))
            def grid_info(m):
                p=m.info.origin.position;q=m.info.origin.orientation
                return {'width':m.info.width,'height':m.info.height,'resolution':m.info.resolution,
                        'origin':[p.x,p.y,p.z],'orientation':[q.x,q.y,q.z,q.w]}
            comparison={'scope':'Same real map/costmap/pose; ranking heuristic only, no simulated motion',
                        'map':grid_info(grid),'costmap':grid_info(costmap),'pose':pose,'radius':args.radius}
            for policy in ('legacy','coverage'):
                t=time.monotonic()
                result=search_frontiers(grid,pose,pose[:2],args.radius,[pose[:2]],costmap=costmap,policy=policy)
                result['analysis_wall_seconds']=time.monotonic()-t
                for g in result['goals']:
                    col,row=world_to_cell(*g['target'][:2],grid.info)
                    g['same_input_visible_unknown']=visible_unknown_cells(raw,row,col,grid.info.resolution)
                comparison[policy]=result
            (output/'same-input.json').write_text(json.dumps(comparison,ensure_ascii=False,indent=2))
            # Pump new messages after the bounded synchronous analysis, so no
            # stale sensor sample is used for the real mission.
            node.pump();grid,pose=snapshot()
        start=node.sample();initial=known_area(grid,pose[:2],args.radius)
        np.save(output/'map-start.npy',np.asarray(grid.data).reshape(grid.info.height,grid.info.width))
        report.update(start=start,center=pose[:2],radius=args.radius,known_area_start_m2=initial)
        assert explorer.start(args.radius,(args.timeout+60)/60),explorer.text
        end=time.monotonic()+args.timeout;moving_at=None;interrupted=False;loss_until=0.;next_progress=0.
        while time.monotonic()<end:
            node.pump(poll=time.monotonic()>=loss_until)
            if time.monotonic()>=loss_until:explorer.poll()
            node.sample()
            if time.monotonic()>=next_progress:
                progress={'phase':explorer.phase,'navigation':node.session.phase,'completed':explorer.completed,
                          'reason':explorer.text,'target':explorer.target,'events':len(explorer.events)}
                (output/'progress.json').write_text(json.dumps(progress,ensure_ascii=False,indent=2))
                print(json.dumps(progress,ensure_ascii=False),flush=True);next_progress=time.monotonic()+5
            if node.session.phase=='moving' and moving_at is None:moving_at=node.now()
            if args.interrupt and moving_at is not None and node.now()-moving_at>=2 and not interrupted:
                interrupted=True
                if args.interrupt=='manual':node.session.stop_pub.publish(Twist())
                elif args.interrupt=='cancel':explorer.stop()
                else:loss_until=time.monotonic()+2.5
            if not explorer.active:break
            if not args.interrupt and explorer.completed>=args.goals:
                explorer.stop('本次验证的探索点数已完成。');break
        else:raise TimeoutError(explorer.text)
        grid,pose=snapshot();final_area=known_area(grid,report['center'],args.radius)
        np.save(output/'map-end.npy',np.asarray(grid.data).reshape(grid.info.height,grid.info.width))
        report.update(completed_goals=explorer.completed,events=explorer.events,reason=explorer.text,
                      known_area_end_m2=final_area,known_area_gain_m2=final_area-initial,interrupted=interrupted)
        settle=node.now();wall=time.monotonic()
        while node.now()-settle<2 and time.monotonic()-wall<30:node.pump();explorer.poll();node.sample()
        quiet=node.sample();settle=node.now();wall=time.monotonic();quiet_rows=[]
        while node.now()-settle<2 and time.monotonic()-wall<30:
            node.pump();explorer.poll();quiet_rows.append(node.sample())
        final=node.sample()
        report.update(end=final,stop_drift_m=math.hypot(final['truth_x']-quiet['truth_x'],final['truth_y']-quiet['truth_y']),
            stopped_drive_max=max([max(abs(r['drive_x']),abs(r['drive_w'])) for r in quiet_rows] or [math.inf]),
            physical_excursion_m=max(math.hypot(r['truth_x']-start['truth_x'],r['truth_y']-start['truth_y']) for r in node.trace),
            realtime_factor=(final['sim']-start['sim'])/(final['wall']-start['wall']))
        assert not explorer.active and report['stopped_drive_max']<1e-6 and report['stop_drift_m']<.03,'Not stopped'
        if args.interrupt:assert interrupted and explorer.completed<args.goals,'Interruption not exercised'
        else:
            assert explorer.completed>=args.goals,'Not enough autonomous goal arrivals'
            assert report['physical_excursion_m']>1.,'No substantial physical exploration'
            assert report['known_area_gain_m2']>1.,'No measured map expansion'
        report['status']='PASS'
    except Exception as error:report['error']=str(error)
    finally:
        explorer.close();node.session.close();deadline=time.monotonic()+15
        while not node.session.stopped() and time.monotonic()<deadline:node.pump()
        report.setdefault('events',explorer.events);report.setdefault('reason',explorer.text)
        if node.trace:
            with (output/'trace.csv').open('w',newline='') as stream:
                writer=csv.DictWriter(stream,fieldnames=node.trace[0]);writer.writeheader();writer.writerows(node.trace)
        (output/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
        print(json.dumps(report,ensure_ascii=False,indent=2),flush=True)
        node.destroy_node();rclpy.shutdown()
    raise SystemExit(report['status']!='PASS')


if __name__=='__main__':main()
