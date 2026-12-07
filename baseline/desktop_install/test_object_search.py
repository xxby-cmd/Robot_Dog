import sys,unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'go2_jazzy'))
from object_search_core import Confirmation,measured_box_point,LABELS
class ObjectSearchTests(unittest.TestCase):
    def test_supported_stationary_items_only(self):
        self.assertEqual(set(LABELS.values()),{'chair','bottle'})
    def test_repeated_stamp_is_not_evidence(self):
        c=Confirmation()
        for _ in range(4):self.assertIsNone(c.accept((1,0,'optical'),[1,2,0],.8,1))
        self.assertIsNone(c.accept((2,0,'optical'),[1.2,2,0],.8,2))
        self.assertIsNotNone(c.accept((3,0,'optical'),[1.1,2,0],.8,3))
    def test_short_miss_retains_evidence_and_inconsistent_position_resets(self):
        c=Confirmation()
        c.accept((1,0,''),[1,0,0],.8,1)
        c.accept((2,0,''),None,0,2)
        c.accept((3,0,''),[1,0,0],.8,3)
        self.assertEqual(len(c.samples),2)
        c.accept((4,0,''),[4,0,0],.8,4)
        self.assertIsNone(c.accept((5,0,''),[4,0,0],.8,5))
    def test_short_dropout_does_not_force_false_negative_but_evidence_expires(self):
        c=Confirmation()
        c.accept((1,0,''),[1,0,0],.8,1)
        c.accept((2,0,''),None,0,2)
        c.accept((3,0,''),[1.1,0,0],.8,3)
        self.assertIsNotNone(c.accept((4,0,''),[1.2,0,0],.8,4))
        c.prune(11);self.assertFalse(c.samples)

    def test_weak_detections_cannot_finish_mission(self):
        c=Confirmation()
        for i in range(5):
            self.assertIsNone(c.accept((i,0,''),[1,0,0],.39,i*.2))
        self.assertIsNone(c.accept((5,0,''),[1,0,0],.8,1))
        self.assertIsNotNone(c.accept((6,0,''),[1,0,0],.8,1.2))

    def test_valid_depth_and_reject_missing_or_mixed(self):
        k=[40,0,20,0,40,20,0,0,1];b=(20,20,20,20)
        d=np.full((40,40),2.)
        np.testing.assert_allclose(measured_box_point(d,k,b),[-.025,-.025,2.])
        self.assertIsNone(measured_box_point(np.full_like(d,np.nan),k,b))
        d[:,20:]=4
        self.assertIsNone(measured_box_point(d,k,b))
        self.assertIsNone(measured_box_point(d,k,(2,2,20,20)))
if __name__=='__main__':unittest.main()
