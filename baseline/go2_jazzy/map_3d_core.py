"""Bounded multi-resolution surface storage, independent of ROS."""
import numpy as np

class VoxelSurface:
    def __init__(self, resolution=.06, limit=250000):
        self.resolution = resolution
        self.limit = limit
        self.cells = {}

    def add(self, points, detail=None):
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        points = points[np.isfinite(points).all(axis=1)]
        if not len(points):return 0
        keys = np.floor(points/self.resolution).astype(np.int64)
        unique, indexes = np.unique(keys, axis=0, return_index=True)
        for key, index in zip(unique, indexes):
            tup = tuple(key)
            if tup not in self.cells and len(self.cells)>=self.limit:continue
            old = self.cells.get(tup)
            point = points[index].copy()
            self.cells[tup] = point if old is None else (old+point)*.5
        return len(points)

    def points(self):
        return np.asarray(list(self.cells.values()),dtype=np.float32).reshape(-1,3)


class LayeredSurface:
    """Coarse global surface, finer nearby observations; no invented surfaces."""
    resolution=.12
    detail_resolution=.06
    detail_range=2.5
    def __init__(self):
        self.coarse=VoxelSurface(self.resolution,40000)
        self.detail=VoxelSurface(self.detail_resolution,120000)

    def add(self, points, detail=None):
        self.coarse.add(points)
        if detail is not None and np.any(detail):self.detail.add(points[detail])

    def points(self):
        coarse=self.coarse.points();fine=self.detail.points()
        if not len(fine):return coarse
        detailed={tuple(k) for k in np.floor(fine/self.resolution).astype(np.int64)}
        keep=np.array([tuple(k) not in detailed for k in np.floor(coarse/self.resolution).astype(np.int64)],dtype=bool)
        return np.concatenate((coarse[keep],fine))

    def statistics(self):
        return {'coarse_vertices':len(self.coarse.cells),'fine_vertices':len(self.detail.cells),'coarse_resolution_m':self.resolution,'fine_resolution_m':self.detail_resolution,'near_detail_range_m':self.detail_range,'capacity':self.coarse.limit+self.detail.limit}



class FocusSurface:
    """Persist a coarse historical map, replace high-detail observations with current gaze."""
    resolution=.12
    detail_resolution=.03
    detail_range=6.
    focus_limit=30000
    background_color=np.array([116,139,158],dtype=np.uint8)
    def __init__(self):
        self.coarse=VoxelSurface(self.resolution,40000)
        self.view_masks={}
        self.clear_focus()

    def record_camera_views(self,points,origin):
        """Bounded horizontal direction evidence for actual camera endpoints.
        No unobserved surface or visibility behind an endpoint is inferred.
        """
        points=np.asarray(points,dtype=float).reshape(-1,3)
        origin=np.asarray(origin,dtype=float).reshape(3)
        if not np.isfinite(origin).all():return
        delta=origin[:2]-points[:,:2]
        valid=np.isfinite(points).all(axis=1)&(np.linalg.norm(delta,axis=1)>=.15)
        if not valid.any():return
        keys=np.floor(points[valid]/self.resolution).astype(np.int64)
        angle=np.arctan2(delta[valid,1],delta[valid,0])
        sector=np.floor((angle+np.pi)/(2*np.pi)*8).astype(np.int64)%8
        for x,y,z,d in np.unique(np.column_stack((keys,sector)),axis=0):
            key=(int(x),int(y),int(z))
            if key in self.coarse.cells:
                self.view_masks[key]=self.view_masks.get(key,0)|(1<<int(d))

    def camera_view_counts(self,points):
        keys=np.floor(np.asarray(points).reshape(-1,3)/self.resolution).astype(np.int64)
        return np.fromiter((self.view_masks.get(tuple(k),0).bit_count() for k in keys),
                           dtype=np.uint8,count=len(keys))

    def view_statistics(self):
        counts=np.fromiter((m.bit_count() for m in self.view_masks.values()),dtype=np.uint8)
        return {'camera_observed_coarse_cells':len(counts),
                'one_direction_cells':int(np.count_nonzero(counts==1)),
                'multiple_direction_cells':int(np.count_nonzero(counts>=2)),
                'direction_sectors':8,'direction_scope':'horizontal camera endpoint evidence only; not completeness'}

    def clear_focus(self):
        self.focus=np.empty((0,3),dtype=np.float32)
        self.colors=np.empty((0,3),dtype=np.uint8)
        self.color_matched=False

    def add(self,points,detail=None):
        self.coarse.add(points)

    def replace_focus(self,points,colors=None):
        points=np.asarray(points,dtype=np.float32).reshape(-1,3)
        valid=np.isfinite(points).all(axis=1)
        if colors is not None:
            colors=np.asarray(colors,dtype=np.uint8).reshape(-1,3)
            if len(colors)!=len(points):raise ValueError('RGB and XYZ count mismatch')
            colors=colors[valid]
        points=points[valid]
        if not len(points):self.clear_focus();return
        _,ids=np.unique(np.floor(points/self.detail_resolution).astype(np.int64),axis=0,return_index=True)
        if len(ids)>self.focus_limit:
            ids=ids[np.linspace(0,len(ids)-1,self.focus_limit,dtype=int)]
        self.focus=points[ids].copy()
        self.color_matched=colors is not None
        if self.color_matched:self.colors=colors[ids].copy()
        else:
            self.colors=np.tile(np.array([92,212,219],dtype=np.uint8),(len(ids),1))

    def merged(self):
        coarse=self.coarse.points()
        if len(self.focus):
            covered={tuple(k) for k in np.floor(self.focus/self.resolution).astype(np.int64)}
            keep=np.array([tuple(k) not in covered for k in np.floor(coarse/self.resolution).astype(np.int64)],dtype=bool)
            coarse=coarse[keep]
        points=np.concatenate((coarse,self.focus))
        colors=np.concatenate((np.tile(self.background_color,(len(coarse),1)),self.colors))
        layers=np.concatenate((np.zeros(len(coarse),dtype=np.uint8),np.full(len(self.focus),1 if self.color_matched else 2,dtype=np.uint8)))
        return points,colors,layers

    def points(self):
        return self.merged()[0]

    def statistics(self):
        return {'coarse_vertices':len(self.coarse.cells),'focus_vertices':len(self.focus),
                'focus_rgb_matched':self.color_matched,'coarse_resolution_m':self.resolution,
                'focus_resolution_m':self.detail_resolution,'focus_range_m':self.detail_range,
                'capacity':self.coarse.limit+self.focus_limit,
                'focus_scope':'latest accepted actual camera frame; older observations remain coarse'}


def save_ply(path, points, rgb=None):
    # Height colors are explicitly visualization colors, not RGB measurements.
    if rgb is None:
        color = np.clip((points[:,2]+.1)/3.3,0,1)
        rgb = np.column_stack((40+210*color, 170-95*color, 225-140*color)).astype(np.uint8)
    records=np.empty(len(points),dtype=[('x','<f4'),('y','<f4'),('z','<f4'),('r','u1'),('g','u1'),('b','u1')])
    for i,name in enumerate(('x','y','z')):records[name]=points[:,i]
    for i,name in enumerate(('r','g','b')):records[name]=rgb[:,i]
    stage=path.with_suffix('.tmp')
    with stage.open('wb') as stream:
        stream.write(('ply\nformat binary_little_endian 1.0\nelement vertex '+str(len(points))+'\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n').encode())
        records.tofile(stream)
    stage.replace(path)
