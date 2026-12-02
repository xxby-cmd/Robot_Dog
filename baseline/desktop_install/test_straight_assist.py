"""Manual feedback invariants; physical comparisons use the real simulator."""
import math
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'go2_jazzy'))
from teleop_settings import StraightAssist,load_assist,save_assist,validate

ZERO=(0.,)*6
FORWARD=(.12,0.,0.,0.,0.,0.)


class StraightFeedback(unittest.TestCase):
    def test_heading_and_lateral_errors_turn_back_to_line(self):
        a=StraightAssist();a.apply(FORWARD,(0.,0.,0.))
        self.assertLess(a.apply(FORWARD,(.3,.02,.04))[-1],0)
        self.assertGreater(a.apply(FORWARD,(.3,-.02,-.04))[-1],0)

    def test_reverse_lateral_sign(self):
        a=StraightAssist();v=(-.12,0.,0.,0.,0.,0.);a.apply(v,(0.,0.,0.))
        self.assertGreater(a.apply(v,(-.3,.1,0.))[-1],0)

    def test_wrapped_heading_and_correction_bound(self):
        a=StraightAssist();a.apply(FORWARD,(0.,0.,math.pi-.01))
        self.assertAlmostEqual(a.apply(FORWARD,(0.,0.,-math.pi+.01))[-1],-.03)
        self.assertLessEqual(abs(a.apply(FORWARD,(0.,100.,0.))[-1]),.25)

    def test_feedback_loss_requires_release_even_after_recovery(self):
        a=StraightAssist();a.apply(FORWARD,(0.,0.,0.))
        self.assertEqual(a.apply(FORWARD,None),ZERO)
        self.assertEqual(a.apply(FORWARD,(0.,0.,0.)),ZERO)
        a.apply(ZERO,None)
        self.assertEqual(a.apply(FORWARD,(0.,0.,0.)),FORWARD)

    def test_pure_walking_without_odometry_preserved(self):
        a=StraightAssist();self.assertEqual(a.apply(FORWARD,None),FORWARD)
        self.assertEqual(a.state,'unavailable')

    def test_stop_explicit_turn_and_disable_reset_target(self):
        for interrupt in [ZERO,(1000.,0.,0.,0.,0.,-7.),(0.,0.,0.,0.,0.,9.)]:
            a=StraightAssist();a.apply(FORWARD,(0.,0.,0.))
            self.assertEqual(a.apply(interrupt,(0.,0.,1.)),interrupt)
            self.assertEqual(a.apply(FORWARD,(1.,2.,1.)),FORWARD)
        a=StraightAssist();a.apply(FORWARD,(0.,0.,0.))
        self.assertEqual(a.apply(FORWARD,(0.,0.,1.),enabled=False),FORWARD)

    def test_user_linear_input_and_numeric_settings_stay_unbounded(self):
        v=(1e9,0.,0.,0.,0.,0.);a=StraightAssist();a.apply(v,(0.,0.,0.))
        self.assertEqual(a.apply(v,(0.,.1,1.))[0],v[0])
        self.assertEqual(validate({'forward':1e9,'reverse':-1e9,'turn':0.})['reverse'],-1e9)

    def test_assist_config_compatible_with_no_existing_file(self):
        with tempfile.TemporaryDirectory() as directory:
            p=Path(directory)/'assist.json';self.assertTrue(load_assist(p))
            save_assist(False,p);self.assertFalse(load_assist(p))
            with self.assertRaises(ValueError):save_assist('false',p)


if __name__=='__main__':unittest.main()
