"""Frontier geometry and mission takeover/late-worker regressions."""
from concurrent.futures import Future
import math
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parent))
import vm as desktop_vm  # Preserve the host module before the legacy guest tools path.
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'go2_jazzy'))
import numpy as np
from exploration_core import search_frontiers,cell_world,clear_goal,known_area,positive,map_signature,known_navigation_cost,visible_unknown_cells
from exploration_session import ExplorationSession
from navigation_core import CommandAuthority,bound_navigation,ZERO


def grid(angle=0.):
    data=np.full((80,80),-1);data[15:65,15:65]=0
    return NS(info=NS(width=80,height=80,resolution=.1,origin=NS(
        position=NS(x=-4.,y=-4.),orientation=NS(x=0.,y=0.,z=math.sin(angle/2),w=math.cos(angle/2)))),data=data.ravel().tolist())


class Geometry(unittest.TestCase):
    def test_local_search_matches_pre_optimization_full_grid_results(self):
        reference=json.loads((Path(__file__).with_name('fixtures')/'frontier_pre_optimization.json').read_text())
        for angle in (0.,.6,-1.9):
            g=grid(angle);pose=(*cell_world(40,40,g.info),angle)
            radius=reference['radius'];expected=reference['results'][str(angle)]
            padding=100;size=g.info.width+2*padding
            data=np.full((size,size),-1,dtype=np.int16)
            data[padding:padding+80,padding:padding+80]=np.asarray(g.data).reshape(80,80)
            shift=padding*g.info.resolution;c,s=math.cos(angle),math.sin(angle)
            info=NS(width=size,height=size,resolution=g.info.resolution,origin=NS(
                position=NS(x=g.info.origin.position.x-c*shift+s*shift,
                            y=g.info.origin.position.y-s*shift-c*shift),
                orientation=g.info.origin.orientation))
            large=NS(info=info,data=data.ravel().tolist())
            actual=search_frontiers(large,pose,pose[:2],radius,costmap=large,policy='legacy')
            self.assertEqual(actual['frontiers'],expected['frontiers'])
            self.assertEqual(len(actual['goals']),len(expected['goals']))
            # Symmetric candidates may exchange rank at floating-point ties.
            key=lambda goal:tuple(round(v,6) for v in goal['target'][:2])
            for a,b in zip(sorted(actual['goals'],key=key),sorted(expected['goals'],key=key)):
                np.testing.assert_allclose(a['target'],b['target'],atol=1e-9)
                np.testing.assert_allclose(a['frontier'],b['frontier'],atol=1e-9)
                self.assertAlmostEqual(a['score'],b['score'])

    def test_known_free_approach_not_unknown(self):
        g=grid();r=search_frontiers(g,(0.,0.,0.),(0.,0.),4.,costmap=g)
        self.assertTrue(r['goals'])
        for candidate in r['goals']:
            x,y,_=candidate['target'];self.assertTrue(known_navigation_cost(g,x,y));__import__('navigation_core').validate_goal(x,y,0.,g)
            self.assertAlmostEqual(candidate['target'][2],math.atan2(y,x))
            self.assertLessEqual(math.hypot(x,y),3.35)
            self.assertLessEqual(candidate['route_m'],2.5)

    def test_fully_observed_scope_has_no_frontier(self):
        g=grid();self.assertFalse(search_frontiers(g,(0.,0.,0.),(0.,0.),1.,costmap=g)['goals'])
        self.assertAlmostEqual(known_area(g,(0.,0.),1.),3.16,places=2)

    def test_robot_in_unsafe_space_does_not_snap_across_wall(self):
        g=grid();g.data[40*80+40]=100
        self.assertFalse(search_frontiers(g,(0.,0.,0.),(0.,0.),4.,costmap=g)['goals'])

    def test_actual_costmap_required_and_inflation_blocks_route(self):
        g=grid();p=(1.8,0.,0.)
        self.assertFalse(search_frontiers(g,p,p[:2],6.)['goals'])
        result=search_frontiers(g,p,p[:2],6.,costmap=g)
        self.assertTrue(result['goals'])
        blocked=grid();blocked.data=[100]*6400
        self.assertFalse(search_frontiers(g,p,p[:2],6.,costmap=blocked)['goals'])
        self.assertEqual(g.data[0],-1)

    def test_unknown_centers_remain_blocked_even_if_costmap_is_free(self):
        g=grid();c=grid();c.data=[0]*6400
        result=search_frontiers(g,(0.,0.,0.),(0.,0.),6.,costmap=c)
        self.assertTrue(result['goals'])
        for item in result['goals']:
            __import__('navigation_core').validate_goal(*item['target'],g)
        self.assertEqual(sum(v<0 for v in g.data),3900)

    def test_thin_measured_corridor_uses_real_costmap_clearance(self):
        g=grid();a=np.full((80,80),-1);a[39:42,30:70]=0;g.data=a.ravel().tolist()
        cost=grid();cost.data=[0]*6400
        result=search_frontiers(g,(0.,0.,0.),(0.,0.),6.,costmap=cost)
        self.assertTrue(result['goals'])
        self.assertEqual(sum(v<0 for v in g.data),6280)
        for candidate in result['goals']:
            __import__('navigation_core').validate_goal(*candidate['target'],g)

    def test_rotated_origin_and_exclusions(self):
        g=grid(.7);p=cell_world(40,40,g.info)
        first=search_frontiers(g,(*p,.7),p,4.,costmap=g)
        self.assertTrue(first['goals']);excluded=[item['target'][:2] for item in first['goals']]
        second=search_frontiers(g,(*p,.7),p,4.,excluded,costmap=g)
        for item in second['goals']:
            self.assertTrue(all(math.dist(item['target'][:2],e)>=.8 for e in excluded))

    def test_visibility_stops_at_wall_until_a_gap_is_seen(self):
        a=np.zeros((120,120),dtype=np.int16)
        a[:,60:]=-1;a[:,59]=100
        self.assertEqual(visible_unknown_cells(a,60,45,.05),0)
        a[52:68,59]=0
        self.assertGreater(visible_unknown_cells(a,60,45,.05),0)

    def test_small_unknown_pocket_has_safe_fallback(self):
        g=grid();g.info.resolution=.05;g.info.origin.position.x=-2.;g.info.origin.position.y=-2.
        a=np.zeros((80,80),dtype=np.int16);a[40,55:57]=-1;g.data=a.ravel().tolist()
        c=grid();c.info=g.info;c.data=[0]*6400
        legacy=search_frontiers(g,(0,0,0),(0,0),2.5,costmap=c,policy='legacy')
        improved=search_frontiers(g,(0,0,0),(0,0),2.5,costmap=c)
        self.assertFalse(legacy['goals'])
        self.assertTrue(improved['small_frontier_fallback'])
        for goal in improved['goals']:
            self.assertGreaterEqual(goal['visible_unknown_cells'],2)
            validate=__import__('navigation_core').validate_goal
            validate(*goal['target'],g)

    def test_same_boundary_alternate_direction_survives_excluded_clipped_goal(self):
        a=np.full((100,100),-1,dtype=np.int16);a[10:90,10:90]=0
        info=NS(width=100,height=100,resolution=.1,origin=NS(
            position=NS(x=-5.,y=-5.),orientation=NS(x=0.,y=0.,z=0.,w=1.)))
        g=NS(info=info,data=a.ravel().tolist());c=NS(info=info,data=[0]*10000)
        pose=(0.,0.,0.)
        initial=search_frontiers(g,pose,pose[:2],6.,max_step=1.4,costmap=c,policy='legacy')
        excluded=[initial['goals'][0]['target'][:2]]
        old=search_frontiers(g,pose,pose[:2],6.,excluded,max_step=1.4,costmap=c,policy='legacy')
        new=search_frontiers(g,pose,pose[:2],6.,excluded,max_step=1.4,costmap=c)
        self.assertFalse(old['goals']);self.assertTrue(new['goals'])
        for goal in new['goals']:
            self.assertGreaterEqual(math.dist(goal['target'][:2],excluded[0]),.8)
            self.assertLessEqual(goal['route_m'],1.4)
            self.assertTrue(known_navigation_cost(c,*goal['target'][:2]))

    def test_unreachable_frontier_does_not_claim_complete(self):
        g=grid();a=np.full((80,80),-1);a[30:50,30:50]=0;g.data=a.ravel().tolist()
        c=grid();cost=np.full((80,80),100);cost[39:42,39:42]=0;c.data=cost.ravel().tolist()
        r=search_frontiers(g,(0,0,0),(0,0),4.,costmap=c)
        self.assertFalse(r['goals']);self.assertTrue(r['unreachable_remaining'])

    def test_invalid_bounds(self):
        for value in [0,-1,float('nan'),float('inf')]:
            with self.assertRaises(ValueError):positive(value)

    def test_candidate_outside_revised_map_is_invalid_not_exception(self):
        self.assertFalse(clear_goal(grid(),50.,0.))
        self.assertFalse(clear_goal(grid(),float('nan'),0.))

    def test_subcell_offset_checks_intersecting_unknown_or_occupied_corner(self):
        for value in [-1,100]:
            g=grid();g.info.resolution=.05;g.info.origin.position.x=0.;g.info.origin.position.y=0.
            g.data=[0]*6400;g.data[45*80+52]=value
            self.assertFalse(clear_goal(g,2.049,2.049,radius=.60))

    def test_content_signature_changes_without_robot_motion(self):
        g=grid();old=map_signature(g);g.data[10]=0
        self.assertNotEqual(map_signature(g),old)

    def test_automatic_output_uses_configured_reference_without_restricting_manual(self):
        for v,w in [(.3,1.758),(-.3,-1.758),(.12,.5),(-.3,.1)]:
            limited=bound_navigation((v,0.,0.,0.,0.,w),.12,.25)
            self.assertLessEqual(abs(limited[0]),.120001);self.assertLessEqual(abs(limited[5]),.250001)
            self.assertAlmostEqual(limited[0]/limited[5],v/w)
        self.assertEqual(bound_navigation((3.,0.,0.,0.,0.,4.),10.,10.),(3.,0.,0.,0.,0.,4.))
        a=CommandAuthority();a.manual((3.,0.,0.,0.,0.,4.),1.)
        self.assertEqual(a.output(1.1),(3.,0.,0.,0.,0.,4.))
        self.assertEqual(bound_navigation(ZERO,.12,.25),ZERO)
        with self.assertRaises(ValueError):bound_navigation(ZERO,float('inf'),.25)


class FakeNavigation:
    def __init__(self):
        self.router={'manual_revision':4,'motion_healthy':True,'navigation_healthy':True,'clock_seconds':10.}
        self.router_received=time.monotonic();self.phase='ready';self.result_pending=False
        self.generation=None;self.pending_goals=set();self.pending_arms=set();self.pending_results=set();self.barrier=set()
        self.global_costmap=grid();self.costmap_received=time.monotonic()
        self.path_validator=None;self.text='';self.sent=[];self.cancelled=0;self.failure_kind=''
    def costmap_fresh(self):return self.global_costmap is not None
    def ready(self):return True
    def start(self):pass
    def cancel(self,text):self.cancelled+=1;self.phase='cancelled'
    def send(self,target):self.sent.append(target);self.phase='planning';return True


class Mission(unittest.TestCase):
    def setUp(self):
        self.g=grid();self.nav=FakeNavigation()
        self.e=ExplorationSession(self.nav,lambda:(self.g,(0.,0.,0.)))
        self.addCleanup(self.e.close)
        self.assertTrue(self.e.start());self.e.poll()

    def test_manual_between_goals_never_restarts(self):
        self.nav.router['manual_revision']+=1;self.e.poll()
        self.assertFalse(self.e.active);self.assertEqual(self.nav.sent,[])
        self.e.poll();self.assertEqual(self.nav.sent,[])

    def test_cancelled_worker_cannot_send(self):
        f=Future();self.e.future=f;self.e.analysis_epoch=self.e.epoch
        self.e.stop();self.e.poll();self.assertEqual(self.nav.sent,[])

    def test_empty_result_from_old_map_does_not_finish_new_map(self):
        old=map_signature(self.g);self.g.data[0]=0
        f=Future();f.set_result({'goals':[],'frontiers':0,'area':0.,'reason':'none','map_signature':old,'costmap_signature':map_signature(self.nav.global_costmap)})
        self.e.future=f;self.e.analysis_epoch=self.e.epoch;self.e.analysis_pose=(0.,0.,0.)
        self.e.poll();self.assertTrue(self.e.active);self.assertIsNone(self.e.future)

    def test_changed_costmap_empty_result_is_recomputed(self):
        old=map_signature(self.nav.global_costmap);self.nav.global_costmap.data[0]=0
        f=Future();f.set_result({'goals':[],'frontiers':0,'area':0.,'reason':'none',
            'map_signature':map_signature(self.g),'costmap_signature':old})
        self.e.future=f;self.e.analysis_epoch=self.e.epoch;self.e.analysis_pose=(0.,0.,0.)
        self.e.poll();self.assertTrue(self.e.active);self.assertIsNone(self.e.future)

    def test_stale_costmap_stops_before_goal(self):
        self.nav.costmap_fresh=lambda:False;self.e.poll()
        self.assertFalse(self.e.active);self.assertEqual(self.nav.sent,[])

    def test_sparse_initial_map_stops_and_requests_real_mapping(self):
        f=Future();f.set_result({'goals':[],'frontiers':0,'area':2.,'reason':'sparse',
                                'bootstrap_needed':True,'map_signature':map_signature(self.g),'costmap_signature':map_signature(self.nav.global_costmap)})
        self.e.future=f;self.e.analysis_epoch=self.e.epoch;self.e.analysis_pose=(0.,0.,0.)
        self.e.poll();self.assertFalse(self.e.active);self.assertEqual(self.nav.sent,[])
        self.assertIn('补图',self.e.text);self.assertEqual(self.e.completed,0)

    def test_health_failure_stops_not_retries(self):
        self.nav.router['navigation_healthy']=False;self.e.poll()
        self.assertFalse(self.e.active);self.assertEqual(self.nav.cancelled,1)
        self.nav.router['navigation_healthy']=True;self.e.poll();self.assertEqual(self.nav.sent,[])

    def test_timeout_cancels(self):
        self.e.started=time.monotonic()-601;self.e.poll()
        self.assertFalse(self.e.active);self.assertEqual(self.nav.cancelled,1)

    def test_navigation_cancel_cannot_be_retried(self):
        self.e.phase='navigating';self.e.target=(1.,0.,0.);self.nav.phase='cancelled';self.e.poll()
        self.assertFalse(self.e.active);self.assertEqual(self.nav.sent,[])

    def test_only_planning_failure_selects_another_boundary(self):
        self.e.phase='navigating';self.e.target=(1.,0.,0.);self.nav.phase='error';self.nav.failure_kind='planning'
        self.e.poll();self.assertTrue(self.e.active);self.assertIn((1.,0.),self.e.excluded)

    def test_success_resets_consecutive_planning_failure_count(self):
        self.e.failed=4;self.e.phase='navigating';self.e.target=(1.,0.,0.);self.nav.phase='arrived'
        self.e.poll();self.assertEqual(self.e.failed,0);self.assertEqual(self.e.completed,1)
        self.e.phase='navigating';self.nav.phase='error';self.nav.failure_kind='planning'
        self.e.poll();self.assertTrue(self.e.active);self.assertEqual(self.e.failed,1)

    def test_arrival_map_wait_tracks_simulation_not_wall_time(self):
        self.e.phase='navigating';self.e.target=(1.,0.,0.);self.nav.phase='arrived';self.e.poll()
        self.e.settled_at-=20;self.nav.router['clock_seconds']+=1.
        self.e.poll();self.assertTrue(self.e.active);self.assertEqual(self.e.phase,'settling')
        self.nav.router['clock_seconds']+=2.1;self.e.poll();self.assertFalse(self.e.active)
        self.assertIn('地图未更新',self.e.text)

    def test_overflowing_duration_is_rejected_before_start(self):
        self.e.stop();self.assertFalse(self.e.start(minutes=1e308));self.assertFalse(self.e.active)

    def test_live_pose_boundary_stops(self):
        self.e.snapshot=lambda:(self.g,(5.5,0.,0.));self.e.poll()
        self.assertFalse(self.e.active);self.assertEqual(self.nav.cancelled,1)

    def test_busy_action_cannot_start_new_mission(self):
        self.e.stop();self.nav.pending_goals.add(object());self.assertFalse(self.e.start())

    def test_path_boundary_checks_whole_route(self):
        path=NS(poses=[NS(pose=NS(position=NS(x=x,y=0.))) for x in [0.,1.,5.5,1.]])
        self.assertFalse(self.nav.path_validator(path))

    def test_manual_revision_survives_non_manual_generation_changes(self):
        a=CommandAuthority();a.manual((0.,)*6,1.);revision=a.manual_revision
        a.disable('release');self.assertEqual(a.manual_revision,revision)
        a.manual((0.,)*6,2.);self.assertGreater(a.manual_revision,revision)


if __name__=='__main__':unittest.main()
