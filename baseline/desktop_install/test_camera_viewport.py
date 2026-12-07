import sys
import unittest
from pathlib import Path
from unittest.mock import patch,Mock
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'go2_jazzy'))
from gazebo_viewport import GazeboViewport
import focus_robot


class ViewportGeometryTests(unittest.TestCase):
    def test_stale_native_size_repaired_even_if_requested_size_cached(self):
        v=GazeboViewport.__new__(GazeboViewport)
        v.window=42;v.size=(656,606)
        v.geometry=Mock(return_value=(0,0,1280,660))
        v.call=Mock()
        v.resize(656,606)
        v.call.assert_called_once_with('XMoveResizeWindow',42,0,0,656,606)

    def test_correct_size_no_unnecessary_resize(self):
        v=GazeboViewport.__new__(GazeboViewport)
        v.window=42;v.size=(100,100)
        v.geometry=Mock(return_value=(0,0,656,606))
        v.call=Mock()
        v.resize(656,606)
        v.call.assert_not_called()
        self.assertEqual(v.size,(656,606))

    def test_center_is_one_shot_not_follow(self):
        with patch.object(focus_robot,'request') as req,patch.object(focus_robot.subprocess,'run',return_value=Mock(returncode=0)):
            focus_robot.center_robot()
            self.assertEqual(req.call_args_list[0].args,('/gui/follow','gz.msgs.StringMsg','data: ""'))
            self.assertEqual(req.call_args_list[1].args,('/gui/move_to','gz.msgs.StringMsg','data: "go2"'))


if __name__=='__main__':unittest.main()
