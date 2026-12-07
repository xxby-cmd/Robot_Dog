"""Use production map guards without importing ROS/Tk on the Windows host."""
import ast
from pathlib import Path
import sys
from types import SimpleNamespace as NS
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'go2_jazzy'))
from navigation_core import fresh_timestamp


class MapFreshness(unittest.TestCase):
    def setUp(self):
        self.wall=15.;self.sim=6.
        self.scope={'frames':{'map':NS(header=NS(frame_id='map'))},
                    'received':{'map':0.,'scan':15.,'odom':15.},
                    'received_sim':{'map':5.},'busy':False,
                    'node':NS(get_clock=lambda:NS(now=lambda:NS(nanoseconds=int(self.sim*1e9)))),
                    'time':NS(monotonic=lambda:self.wall),'fresh_timestamp':fresh_timestamp,
                    'pose':lambda:(0.,0.,0.),'TransformException':RuntimeError}
        source=Path(__file__).resolve().parents[1]/'go2_jazzy/slam_panel.py'
        tree=ast.parse(source.read_text(encoding='utf8'))
        functions=[n for n in ast.walk(tree) if isinstance(n,ast.FunctionDef) and
                   n.name in ('map_is_fresh','exploration_snapshot','save')]
        exec(compile(ast.Module(body=functions,type_ignores=[]),str(source),'exec'),self.scope)

    def test_slow_host_does_not_expire_fresh_simulation_map(self):
        self.assertEqual(self.scope['exploration_snapshot']()[1],(0.,0.,0.))

    def test_stale_map_is_rejected_even_after_recent_host_delivery(self):
        self.scope['received']['map']=self.wall;self.sim=8.1
        with self.assertRaises(RuntimeError):self.scope['exploration_snapshot']()

    def test_clock_reset_and_wrong_map_frame_are_rejected(self):
        self.sim=4.
        self.assertFalse(self.scope['map_is_fresh']())
        self.sim=6.;self.scope['frames']['map'].header.frame_id='odom'
        self.assertFalse(self.scope['map_is_fresh']())

    def test_sensor_wall_clock_watchdogs_are_preserved(self):
        for name in ('scan','odom'):
            self.scope['received'][name]=11.
            with self.assertRaises(RuntimeError):self.scope['exploration_snapshot']()
            self.scope['received'][name]=15.

    def test_saving_stale_map_does_not_stop_motion_or_create_output(self):
        messages=[];self.scope['status']=NS(set=messages.append)
        self.sim=8.1;self.scope['save']()
        self.assertTrue(messages);self.assertIn('新鲜地图',messages[0])

    def test_timestamp_nonfinite_missing_and_future_values(self):
        for stamp,now in [(None,1.),(0.,None),(float('nan'),1.),(1.,float('inf')),(2.,1.)]:
            self.assertFalse(fresh_timestamp(stamp,now,3.))
        self.assertTrue(fresh_timestamp(1.1,1.,3.))
        self.assertFalse(fresh_timestamp(1.,1.,0.))


if __name__=='__main__':unittest.main()
