"""Pure measured-evidence gate for classroom stationary household objects."""
from collections import deque
import math
import numpy as np

LABELS={'椅子':'chair','瓶子':'bottle'}
class Confirmation:
    def __init__(self, count=3, spread=.45):
        self.count=count;self.spread=spread;self.samples=deque(maxlen=count);self.stamp=None

    def reset(self):
        self.samples.clear();self.stamp=None

    def prune(self,now):
        while self.samples and now-self.samples[0][0]>6:
            self.samples.popleft()

    def accept(self,stamp,point,score,now):
        self.prune(now)
        # A result is an actual depth/TF sample; never count the same acquisition twice.
        if stamp==self.stamp:return None
        if self.stamp is not None and stamp<=self.stamp:return None
        self.stamp=stamp
        if point is None:return None
        point=np.asarray(point,dtype=float)
        if point.shape!=(3,) or not np.isfinite(point).all() or not math.isfinite(score) or score<.35:
            return None
        if self.samples and any(np.linalg.norm(point-s[1])>self.spread for s in self.samples):
            self.samples.clear()
        self.samples.append((now,point,score))
        if len(self.samples)<self.count or sum(s[2]>=.60 for s in self.samples)<2:return None
        return tuple(np.median(np.stack([x[1] for x in self.samples]),axis=0))


def measured_box_point(depth,calibration,bbox):
    """Robust central depth patch, reject sparse or mixed returns; optical XYZ."""
    depth=np.asarray(depth);h,w=depth.shape
    cx,cy,sx,sy=map(float,bbox)
    k=np.asarray(calibration,dtype=float).reshape(3,3)
    if not np.isfinite([cx,cy,sx,sy]).all() or not np.isfinite(k).all() or sx<6 or sy<6 or k[0,0]<=0 or k[1,1]<=0:return None
    if cx-sx/2<0 or cy-sy/2<0 or cx+sx/2>w+.01 or cy+sy/2>h+.01:return None
    x0,x1=max(0,int(cx-sx*.2)),min(w,int(math.ceil(cx+sx*.2)))
    y0,y1=max(0,int(cy-sy*.2)),min(h,int(math.ceil(cy+sy*.2)))
    patch=depth[y0:y1,x0:x1];valid=np.isfinite(patch)&(patch>=.25)&(patch<=6.)
    if valid.sum()<12 or valid.mean()<.5:return None
    z=float(np.median(patch[valid]))
    # Mixed foreground/background yields uncertain localisation, not success.
    if np.percentile(patch[valid],75)-np.percentile(patch[valid],25)>.6:return None
    yy,xx=np.nonzero(valid & (np.abs(patch-z)<=.3))
    if len(xx)<12:return None
    u,v=float(np.median(xx+x0)),float(np.median(yy+y0))
    ray=np.linalg.solve(k,[u,v,1.])
    return ray*z
