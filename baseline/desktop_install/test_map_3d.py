import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'go2_jazzy'))
from map_3d_core import VoxelSurface, LayeredSurface, FocusSurface


class SurfaceTests(unittest.TestCase):
    def test_invalid_returns_and_capacity(self):
        surface=VoxelSurface(.1,2)
        surface.add([[0,0,0],[float('inf'),0,0],[1,0,0],[2,0,0]])
        self.assertEqual(len(surface.points()),2)
        self.assertTrue(np.isfinite(surface.points()).all())

    def test_detail_stays_local_and_replaces_coarse_display(self):
        surface=LayeredSurface()
        points=np.array([[.01,.01,.01],[.07,.01,.01],[3.01,.01,.01],[3.07,.01,.01]])
        surface.add(points,np.array([True,True,False,False]))
        self.assertEqual(len(surface.coarse.points()),2)
        self.assertEqual(len(surface.detail.points()),2)
        self.assertEqual(len(surface.points()),3)
        self.assertTrue(np.all(surface.detail.points()[:,0]<1))

    def test_unobserved_detail_is_not_fabricated(self):
        surface=LayeredSurface();surface.add(np.array([[3.0,0.,1.]]))
        self.assertEqual(len(surface.detail.points()),0)
        self.assertEqual(len(surface.points()),1)


    def test_new_view_replaces_old_detail_but_keeps_rough_memory(self):
        s=FocusSurface()
        a=np.array([[1.01,0,.4],[1.05,0,.4]])
        b=np.array([[-1.01,0,.4],[-1.05,0,.4]])
        s.add(a);s.replace_focus(a,[[10,20,30],[40,50,60]])
        self.assertEqual(len(s.focus),2)
        s.add(b);s.replace_focus(b,[[70,80,90],[100,110,120]])
        xyz,rgb,layer=s.merged()
        self.assertTrue(np.all(xyz[layer>0,0]<0))
        self.assertTrue(np.any(xyz[layer==0,0]>0))
        self.assertTrue(np.all(layer[layer>0]==1))
        self.assertEqual(set(map(tuple,rgb[layer>0])),{(70,80,90),(100,110,120)})

    def test_focus_cap_geometry_fallback_and_clear(self):
        s=FocusSurface();s.focus_limit=2
        points=np.array([[0,0,.3],[1,0,.3],[2,0,.3],[np.nan,0,0]])
        s.add(points);s.replace_focus(points)
        self.assertEqual(len(s.focus),2)
        self.assertFalse(s.color_matched)
        self.assertEqual(int(np.count_nonzero(s.merged()[2]==2)),2)
        s.clear_focus()
        xyz,rgb,layer=s.merged()
        self.assertEqual(len(xyz),3);self.assertTrue(np.all(layer==0))

    def test_camera_direction_repeats_do_not_inflate_coverage(self):
        s=FocusSurface()
        p=np.array([[1.01,.01,.4],[1.02,.02,.4]])
        s.add(p);s.record_camera_views(p,[0,0,.3]);s.record_camera_views(p,[0,0,.3])
        np.testing.assert_array_equal(s.camera_view_counts(p),[1,1])
        s.record_camera_views(p,[2,0,.3])
        np.testing.assert_array_equal(s.camera_view_counts(p),[2,2])
        self.assertEqual(s.view_statistics()['multiple_direction_cells'],1)
        s.clear_focus()
        self.assertEqual(s.camera_view_counts(p[:1])[0],2)

    def test_camera_evidence_does_not_invent_cells_or_exceed_capacity(self):
        s=FocusSurface();s.coarse.limit=1
        p=np.array([[1.01,.01,.4],[3.01,.01,.4]])
        s.add(p);s.record_camera_views(p,[0,0,.3])
        self.assertEqual(len(s.view_masks),1)
        np.testing.assert_array_equal(s.camera_view_counts(p),[1,0])
        s.record_camera_views([[np.nan,0,0],[1.01,.01,.4]],[np.nan,0,0])
        self.assertEqual(len(s.view_masks),1)

    def test_direction_display_separate_from_rgb(self):
        from map_3d_view import direction_evidence_colors
        actual=direction_evidence_colors([0,1,2,8])
        self.assertEqual(len(set(map(tuple,actual[:3]))),3)
        np.testing.assert_array_equal(actual[2],actual[3])

    def test_color_correspondence_after_invalid_and_voxel_filter(self):
        s=FocusSurface()
        s.replace_focus([[np.inf,0,0],[1.0,0,.4],[1.001,0,.4]],[[1,1,1],[9,8,7],[3,3,3]])
        self.assertEqual(len(s.focus),1)
        np.testing.assert_array_equal(s.colors,[[9,8,7]])


if __name__=='__main__':unittest.main()
