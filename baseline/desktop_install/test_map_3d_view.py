import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'go2_jazzy'))
from map_3d_view import project_surface,DISPLAY_LIMIT,BACKGROUND,project_overhead,depth_camera_preview,MAP_BACKGROUND,observed_surface_mesh,project_mesh,display_occupancy


class SurfaceViewTests(unittest.TestCase):
    def test_empty_and_invalid(self):
        rgb,n=project_surface([[np.nan,0,1]],120,80)
        self.assertEqual(n,0)
        self.assertTrue(np.all(rgb==BACKGROUND))

    def test_rotation_and_zoom_change_actual_projection(self):
        points=np.array([[0,0,.2],[1,.5,1.],[2,0,2.],[1,2,1.]])
        a,n=project_surface(points,260,180)
        b,_=project_surface(points,260,180,azimuth=40.)
        c,_=project_surface(points,260,180,zoom=1.5)
        self.assertEqual(n,4)
        self.assertFalse(np.array_equal(a,b))
        self.assertFalse(np.array_equal(a,c))
        self.assertTrue(np.any(a!=BACKGROUND))

    def test_bounded_display_and_ground_only(self):
        points=np.column_stack((np.linspace(0,5,DISPLAY_LIMIT+200),np.zeros(DISPLAY_LIMIT+200),np.zeros(DISPLAY_LIMIT+200)))
        rgb,n=project_surface(points,140,90)
        self.assertEqual(n,DISPLAY_LIMIT)
        self.assertTrue(np.any(rgb!=BACKGROUND))


    def test_declared_real_colors_are_preserved(self):
        rgb,n=project_surface([[0,0,.5],[1,0,1]],140,90,colors=[[234,32,43],[12,213,45]],layers=[1,0])
        self.assertEqual(n,2)
        self.assertTrue(np.any(np.all(rgb==[234,32,43],axis=-1)))
        self.assertTrue(np.any(np.all(rgb==[12,213,45],axis=-1)))


    def test_overhead_fills_measured_cells_not_unobserved_space(self):
        grid=(np.array([[-1,-1],[-1,0]],dtype=np.int16),(0.,0.),0.,1.)
        empty,t,n=project_overhead([],240,240,grid=grid)
        filled,t2,n2=project_overhead([[.3,.3,.9],[.35,.35,1.2],[1.5,1.5,0.]],240,240,grid=grid)
        self.assertEqual(n,0);self.assertEqual(n2,1);self.assertEqual(t,t2)
        self.assertTrue(np.all(empty==MAP_BACKGROUND))
        self.assertTrue(np.any(np.all(filled==MAP_BACKGROUND,axis=-1)))
        # Feature covers more than a point, but not the whole room.
        changed=np.any(filled!=empty,axis=-1).sum()
        self.assertGreater(changed,30);self.assertLess(changed,2000)

    def test_camera_preview_preserves_observed_color_and_masks_invalid_depth(self):
        rgb=np.array([[[10,20,30],[100,150,200]],[[1,2,3],[7,8,9]]],dtype=np.uint8)
        depth=np.array([[1.,np.inf],[0.,2.]])
        image=depth_camera_preview(rgb,depth)
        np.testing.assert_array_equal(image[0,0],rgb[0,0])
        np.testing.assert_array_equal(image[1,1],rgb[1,1])
        self.assertNotEqual(tuple(image[0,1]),tuple(rgb[0,1]))
        self.assertNotEqual(tuple(image[1,0]),tuple(rgb[1,0]))


    def test_measured_mesh_omits_internal_faces_and_does_not_bridge_gaps(self):
        adjacent=observed_surface_mesh([[.05,.05,.3],[.25,.05,.3]],resolution=.2)
        separated=observed_surface_mesh([[.05,.05,.3],[.65,.05,.3],[0,0,0]],resolution=.2)
        self.assertEqual(adjacent[-1],2);self.assertEqual(len(adjacent[0]),10)
        self.assertEqual(separated[-1],2);self.assertEqual(len(separated[0]),12)
        self.assertFalse(np.any((separated[0][:,:,0]>.21)&(separated[0][:,:,0]<.59)))

    def test_mesh_rotation_changes_solid_render(self):
        m=observed_surface_mesh([[.1,.1,.3],[1.1,.1,.3],[.1,.7,.7]])
        a,_=project_mesh(m,240,160,-48,62)
        b,_=project_mesh(m,240,160,35,30)
        self.assertFalse(np.array_equal(a,b))
        self.assertGreater(np.any(a!=MAP_BACKGROUND,axis=-1).sum(),100)


    def test_occupancy_display_suppresses_thin_rays_but_retains_hits(self):
        raw=np.full((8,8),-1,dtype=np.int16)
        raw[0,:4]=0           # only a thin observed ray
        raw[:4,4:]=0          # genuinely observed free region
        raw[4,4]=100          # isolated occupied observation
        raw[5:7,0]=100        # repeated occupied cells
        before=raw.copy()
        rgb=display_occupancy(raw,.05)
        np.testing.assert_array_equal(raw,before)
        self.assertTrue(np.all(rgb[:4,:4]==[158,171,183]))
        self.assertTrue(np.all(rgb[:4,4:]==[249,250,248]))
        self.assertTrue(np.all(rgb[4:,4:]==[94,108,120]))
        self.assertTrue(np.all(rgb[4:,:4]==[45,57,68]))

    def test_occupancy_display_keeps_map_dimensions_at_edges(self):
        raw=np.zeros((7,9),dtype=np.int16)
        raw[-1,-1]=100
        rgb=display_occupancy(raw,.05)
        self.assertEqual(rgb.shape,(7,9,3))
        self.assertEqual(tuple(rgb[-1,-1]),(94,108,120))


if __name__=='__main__':unittest.main()
