"""Lightweight orthographic point-cloud view for the actual ROS map.

The display budget is independent of the stored map; no map or pose is modified.
"""
import math
import time
import tkinter as tk

import numpy as np

DISPLAY_LIMIT = 24000
BACKGROUND = (20, 31, 46)


def project_surface(points, width, height, azimuth=-48., elevation=28., zoom=1., colors=None, layers=None, include_ground=False):
    """Return bounded XYZ projection without inventing surfaces or colors."""
    points = np.asarray(points, dtype=np.float32).reshape(-1, 3)
    keep=np.isfinite(points).all(axis=1)
    if colors is not None:
        colors=np.asarray(colors,dtype=np.uint8).reshape(-1,3)
        if len(colors)!=len(points):raise ValueError('XYZ/color count mismatch')
    if layers is not None:
        layers=np.asarray(layers,dtype=np.uint8).reshape(-1)
        if len(layers)!=len(points):raise ValueError('XYZ/layer count mismatch')
    # Keep the observed detailed foreground, including floor; simplify coarse
    # ground in the overview. A focus-only view retains every measured surface.
    if not include_ground:
        above=points[:,2]>.06
        if layers is not None:above|=layers>0
        if np.any(keep&above):keep&=above
    points=points[keep]
    if colors is not None:colors=colors[keep]
    if layers is not None:layers=layers[keep]
    if len(points)>DISPLAY_LIMIT:
        def sample(ids,limit):
            return ids if len(ids)<=limit else ids[np.linspace(0,len(ids)-1,limit,dtype=int)]
        if layers is not None and np.any(layers>0):
            close=np.flatnonzero(layers>0);far=np.flatnonzero(layers==0)
            far_limit=min(len(far),max(4000,DISPLAY_LIMIT-len(close)))
            ids=np.concatenate((sample(far,far_limit),sample(close,DISPLAY_LIMIT-far_limit)))
        else:ids=sample(np.arange(len(points)),DISPLAY_LIMIT)
        points=points[ids]
        if colors is not None:colors=colors[ids]
    rgb = np.full((height, width, 3), BACKGROUND, dtype=np.uint8)
    if not len(points):
        return rgb, 0
    center = (points.min(axis=0)+points.max(axis=0))/2
    q = points-center
    a, e = math.radians(azimuth), math.radians(elevation)
    horizontal = q[:, 0]*math.cos(a)-q[:, 1]*math.sin(a)
    distance = q[:, 0]*math.sin(a)+q[:, 1]*math.cos(a)
    vertical = q[:, 2]*math.cos(e)-distance*math.sin(e)
    depth = distance*math.cos(e)+q[:, 2]*math.sin(e)
    span = np.maximum([np.ptp(horizontal), np.ptp(vertical)], .1)
    scale = min(max(1., width-16.)/span[0], max(1., height-16.)/span[1])*zoom
    x = np.rint((horizontal-(horizontal.min()+horizontal.max())/2)*scale+width/2).astype(int)
    y = np.rint(-(vertical-(vertical.min()+vertical.max())/2)*scale+height/2).astype(int)
    # Height is metric color, not camera texture or object classification.
    if colors is None:
        stops = np.array([[91,159,239],[72,218,200],[255,232,120]], dtype=float)
        h = np.clip(points[:,2]/3.3,0,1)
        colors = np.column_stack([np.interp(h,[0,.5,1],stops[:,i]) for i in range(3)]).astype(np.uint8)
    # Use a small screen-space dot rather than one nearly invisible pixel.
    # It only changes visualization, never the stored 3D surface.
    offsets=np.asarray([(0,0),(1,0),(-1,0),(0,1),(0,-1)])
    x=(x[:,None]+offsets[:,0]).reshape(-1)
    y=(y[:,None]+offsets[:,1]).reshape(-1)
    depth=np.repeat(depth,len(offsets));colors=np.repeat(colors,len(offsets),axis=0)
    valid = (x>=0)&(x<width)&(y>=0)&(y<height)
    x,y,depth,colors=x[valid],y[valid],depth[valid],colors[valid]
    # Resolve occlusion per pixel; prefer the surface nearest the virtual camera.
    ids=y*width+x
    order=np.lexsort((-depth,ids))
    _,first=np.unique(ids[order],return_index=True)
    choose=order[first]
    rgb[y[choose],x[choose]]=colors[choose]
    return rgb,len(points)


# A display cell covers a small area, not a hypothesized complete object.
FOOTPRINT_CELL=.20
MAP_BACKGROUND=(221,228,234)
UNKNOWN=(194,204,213)
FREE=(250,250,246)
OCCUPIED=(64,78,91)


def project_overhead(points,width,height,colors=None,layers=None,grid=None,zoom=1.):
    """North-up height-aware schematic: fill ONLY measured footprint cells.

    grid is the real occupancy array, (origin_x,origin_y), yaw, resolution.
    The occupancy grid supplies only bounds; blank space has no free-space claim.
    """
    p=np.asarray(points,dtype=float).reshape(-1,3)
    valid=np.isfinite(p).all(axis=1)
    p=p[valid]
    colors=np.asarray(colors,dtype=np.uint8).reshape(-1,3)[valid] if colors is not None else None
    layers=np.asarray(layers,dtype=np.uint8).reshape(-1)[valid] if layers is not None else None
    bounds=[]
    if len(p):bounds.extend([p[:,:2].min(axis=0),p[:,:2].max(axis=0)])
    if grid is not None:
        values,origin,angle,resolution=grid
        gh,gw=values.shape
        c,s=math.cos(angle),math.sin(angle)
        corners=np.array([[0,0],[gw*resolution,0],[0,gh*resolution],[gw*resolution,gh*resolution]])
        bounds.extend(corners@np.array([[c,s],[-s,c]])+origin)
    image=np.full((height,width,3),MAP_BACKGROUND,dtype=np.uint8)
    if not bounds:return image,None,0
    bounds=np.asarray(bounds)
    lo,hi=bounds.min(axis=0),bounds.max(axis=0)
    center=(lo+hi)/2
    span=np.maximum(hi-lo,.5)
    scale=min(max(1,width-24)/span[0],max(1,height-24)/span[1])*zoom
    # Do not overlay the raw scan-ray raster. The separate 2D map remains
    # authoritative for free/unknown/occupied navigation cells.
    # Top-down footprint of observed non-floor surfaces; each 20 cm cell is
    # drawn as a solid tile with a representative measured maximum height.
    nonfloor=p[:,2]>.12
    q=p[nonfloor]
    if not len(q):return image,(float(center[0]),float(center[1]),scale),0
    keys=np.floor(q[:,:2]/FOOTPRINT_CELL).astype(np.int64)
    order=np.lexsort((-q[:,2],keys[:,1],keys[:,0]))
    _,indices=np.unique(keys[order],axis=0,return_index=True)
    index=order[indices]
    k=keys[index];z=q[index,2]
    # Coarse remembered shapes use a restrained height palette.
    bands=np.digitize(z,[.45,1.2,2.1])
    palette=np.array([[159,181,193],[132,161,176],[102,132,149],[69,91,108]],dtype=np.uint8)[bands]
    if colors is not None and layers is not None:
        selected=layers[nonfloor][index]==1
        measured=colors[nonfloor][index]
        # A light outline-like fill makes dark observed surfaces discernible.
        palette[selected]=np.clip(.8*measured[selected]+.2*np.array([225,232,235]),0,255).astype(np.uint8)
    for j,(kx,ky) in enumerate(k):
        x0=int(math.floor((kx*FOOTPRINT_CELL-center[0])*scale+width/2))
        x1=int(math.ceil(((kx+1)*FOOTPRINT_CELL-center[0])*scale+width/2))
        y0=int(math.floor(height/2-((ky+1)*FOOTPRINT_CELL-center[1])*scale))
        y1=int(math.ceil(height/2-(ky*FOOTPRINT_CELL-center[1])*scale))
        if x1<=0 or y1<=0 or x0>=width or y0>=height:continue
        image[max(0,y0):min(height,y1),max(0,x0):min(width,x1)]=palette[j]
    return image,(float(center[0]),float(center[1]),scale),len(k)


def depth_camera_preview(rgb,depth):
    """Actual same-stamp RGB-D image: no data in invalid depth pixels."""
    image=np.asarray(rgb,dtype=np.uint8).copy()
    depth=np.asarray(depth)
    if image.ndim!=3 or image.shape[2]!=3 or image.shape[:2]!=depth.shape:
        raise ValueError('RGB-D shape mismatch')
    valid=np.isfinite(depth)&(depth>0)
    image[~valid]=[55,67,80]
    return image


def display_occupancy(data,resolution,target_cell=.20,free_fraction=.75):
    """Conservative display-only aggregation; never modify navigation cells.

    Mixed or insufficiently observed cells do not turn into free space. Every
    occupied hit is retained in its display block; isolated hits use soft gray.
    Output keeps original dimensions and map coordinate mapping.
    """
    grid=np.asarray(data)
    if grid.ndim!=2 or not math.isfinite(resolution) or resolution<=0:
        raise ValueError('Invalid occupancy grid or resolution')
    h,w=grid.shape
    block=max(1,int(round(target_cell/resolution)))
    ph=(-h)%block;pw=(-w)%block
    padded=np.pad(grid,((0,ph),(0,pw)),constant_values=-1)
    tiles=padded.reshape((h+ph)//block,block,(w+pw)//block,block)
    hit=np.count_nonzero(tiles>=50,axis=(1,3))
    free=np.count_nonzero((tiles>=0)&(tiles<50),axis=(1,3))
    # Gray means insufficient confirmed free cells, not a claimed obstacle.
    rgb=np.full((*hit.shape,3),(158,171,183),dtype=np.uint8)
    rgb[(hit==0)&(free>=free_fraction*block*block)]=(249,250,248)
    rgb[hit==1]=(94,108,120)
    rgb[hit>=2]=(45,57,68)
    return np.repeat(np.repeat(rgb,block,axis=0),block,axis=1)[:h,:w]


def observed_surface_mesh(points,colors=None,layers=None,resolution=.20,limit=8000):
    """Opaque schematic faces of actually observed 3D cells only.

    Adjacent internal faces are removed. No extrusion to the floor, convex
    hull filling or semantic model substitution. Coarsen only display geometry.
    """
    p=np.asarray(points,dtype=np.float32).reshape(-1,3)
    keep=np.isfinite(p).all(axis=1)&(p[:,2]>.12)
    p=p[keep]
    if colors is not None:colors=np.asarray(colors,dtype=np.uint8).reshape(-1,3)[keep]
    if layers is not None:layers=np.asarray(layers,dtype=np.uint8).reshape(-1)[keep]
    if not len(p):return np.empty((0,4,3),dtype=np.float32),np.empty((0,3)),np.empty((0,3),dtype=np.uint8),resolution,0
    while True:
        keys,indices=np.unique(np.floor(p/resolution).astype(np.int64),axis=0,return_index=True)
        if len(keys)<=limit:break
        resolution*=1.35
    # A restrained palette makes measured geometric surfaces read as shapes.
    height=p[indices,2]
    palette=np.array([[159,181,193],[132,161,176],[102,132,149],[69,91,108]],dtype=np.uint8)[np.digitize(height,[.45,1.2,2.1])]
    if colors is not None and layers is not None:
        focus=layers[indices]==1
        palette[focus]=np.clip(.8*colors[indices][focus]+.2*np.array([225,232,235]),0,255).astype(np.uint8)
    occupied=set(map(tuple,keys))
    face_defs=[
        ((-1,0,0),((0,0,0),(0,1,0),(0,1,1),(0,0,1))),
        ((1,0,0),((1,0,0),(1,0,1),(1,1,1),(1,1,0))),
        ((0,-1,0),((0,0,0),(0,0,1),(1,0,1),(1,0,0))),
        ((0,1,0),((0,1,0),(1,1,0),(1,1,1),(0,1,1))),
        ((0,0,-1),((0,0,0),(1,0,0),(1,1,0),(0,1,0))),
        ((0,0,1),((0,0,1),(0,1,1),(1,1,1),(1,0,1))),
    ]
    faces=[];normals=[];face_colors=[]
    for key,color in zip(keys,palette):
        x,y,z=key
        for direction,vertices in face_defs:
            if (x+direction[0],y+direction[1],z+direction[2]) in occupied:continue
            faces.append(np.asarray(vertices,dtype=np.float32)+key)
            normals.append(direction)
            face_colors.append(color)
    return np.asarray(faces,dtype=np.float32)*resolution,np.asarray(normals,dtype=float),np.asarray(face_colors,dtype=np.uint8),resolution,len(keys)


def project_mesh(mesh,width,height,azimuth=-48.,elevation=62.,zoom=1.):
    """Orthographic, rotatable, solid observed-cell surface visualization."""
    from PIL import Image,ImageDraw
    faces,normals,colors,_,_=mesh
    image=Image.new('RGB',(width,height),MAP_BACKGROUND)
    if not len(faces):return np.asarray(image),None
    a,e=math.radians(azimuth),math.radians(elevation)
    right=np.array([math.cos(a),-math.sin(a),0.])
    up=np.array([-math.sin(a)*math.sin(e),-math.cos(a)*math.sin(e),math.cos(e)])
    view=np.array([math.sin(a)*math.cos(e),math.cos(a)*math.cos(e),math.sin(e)])
    allpoints=faces.reshape(-1,3)
    center=(allpoints.min(axis=0)+allpoints.max(axis=0))/2
    visible=normals@view>1e-8
    faces,normals,colors=faces[visible],normals[visible],colors[visible]
    v=faces-center
    h=v@right;z=v@up;depth=(v@view).mean(axis=1)
    minx,maxx=h.min(),h.max();miny,maxy=z.min(),z.max()
    scale=min(max(1,width-22)/max(.2,maxx-minx),max(1,height-22)/max(.2,maxy-miny))*zoom
    ox=width/2-(minx+maxx)*scale/2
    oy=height/2+(miny+maxy)*scale/2
    pixels=np.stack((np.rint(h*scale+ox),np.rint(-z*scale+oy)),axis=-1).astype(int)
    # Face shading conveys 3D form without mesh-edge/point clutter.
    light=np.array([-.45,-.55,.70]);light/=np.linalg.norm(light)
    shade=.76+.24*np.maximum(0,normals@light)
    fill=np.clip(colors*shade[:,None],0,255).astype(np.uint8)
    draw=ImageDraw.Draw(image)
    for i in np.argsort(depth):
        draw.polygon([tuple(v) for v in pixels[i]],fill=tuple(fill[i]))
    return np.asarray(image),(center,right,up,scale,ox,oy)


def direction_evidence_colors(counts):
    """Gray: no camera evidence, amber: one sector, teal: multiple sectors."""
    counts=np.asarray(counts)
    palette=np.array([[125,139,151],[237,166,61],[40,169,151]],dtype=np.uint8)
    return palette[np.minimum(counts,2).astype(int)]


class SurfaceView:
    def __init__(self,parent):
        self.status=tk.StringVar(value='三维地图 · 等待建图')
        self.heading=tk.Frame(parent)
        self.heading.pack(fill='x')
        tk.Label(self.heading,textvariable=self.status,font=('Noto Sans CJK SC',10,'bold'),fg='#334155').pack(side='left',expand=True)
        self.canvas=tk.Canvas(parent,bg='#dDE4EA',highlightthickness=0,width=1,height=1)
        self.canvas.pack(fill='both',expand=True)
        self.zoom=1.;self.azimuth=-48.;self.elevation=62.;self.drag=None
        self.points=None;self.colors=None;self.layers=None;self.mesh=None
        self.view_counts=None;self.view_evidence=False
        self.grid=None;self.grid_token=None;self.pose=None
        self.camera_mode=False;self.camera_image=None;self.camera_token=None;self.camera_received=0.;self.camera_label='实时'
        self.received=0.;self.token=None;self.key=None
        self.photo=None;self.rendered=0.;self.transform=None;self.raster_size=None
        self.canvas.bind('<ButtonPress-1>',self.press)
        self.canvas.bind('<B1-Motion>',self.rotate)
        self.canvas.bind('<ButtonRelease-1>',lambda _:setattr(self,'drag',None))
        self.canvas.bind('<Double-Button-1>',lambda _:self.reset())
        self.canvas.bind('<Button-4>',lambda _:self.scale(1.15))
        self.canvas.bind('<Button-5>',lambda _:self.scale(1/1.15))
        self.canvas.bind('<MouseWheel>',lambda event:self.scale(1.15 if event.delta>0 else 1/1.15))

    def press(self,event):
        if not self.camera_mode:self.drag=(event.x,event.y)

    def rotate(self,event):
        if self.drag is not None and not self.camera_mode:
            x,y=self.drag
            self.azimuth=(self.azimuth+(event.x-x)*.65)%360
            self.elevation=max(-75.,min(89.,self.elevation+(event.y-y)*.55))
            self.drag=(event.x,event.y)

    def reset(self):
        self.zoom=1.;self.azimuth=-48.;self.elevation=62.

    def scale(self,factor):
        if not self.camera_mode:self.zoom=max(.5,min(4.,self.zoom*factor))

    def set_view_evidence(self,enabled):
        self.view_evidence=bool(enabled);self.mesh=None;self.key=None

    def update(self,points,received,token,colors=None,layers=None,view_counts=None):
        self.points=points;self.colors=colors;self.layers=layers;self.mesh=None
        self.view_counts=view_counts
        self.received=received;self.token=token

    def update_grid(self,grid,token):
        if token!=self.grid_token:self.grid=grid;self.grid_token=token

    def update_pose(self,pose):
        self.pose=pose

    def update_camera(self,image,received,token,label='实时'):
        self.camera_image=image;self.camera_received=received;self.camera_token=token;self.camera_label=label

    def set_camera_mode(self,value):
        self.camera_mode=bool(value)

    def draw_robot(self,width,height):
        self.canvas.delete('map_marker')
        if self.transform is None or self.pose is None:return
        center,right,up,scale,ox,oy=self.transform
        w,h=self.raster_size
        def pixel(p):
            q=np.asarray(p)-center
            return (float(q@right*scale+ox+(width-w)/2),float(-q@up*scale+oy+(height-h)/2))
        x,y,yaw=self.pose;px,py=pixel((x,y,.25))
        ex,ey=pixel((x+.40*math.cos(yaw),y+.40*math.sin(yaw),.25))
        self.canvas.create_oval(px-5,py-5,px+5,py+5,fill='#f59e0b',outline='white',width=2,tags='map_marker')
        self.canvas.create_line(px,py,ex,ey,fill='#9a3412',width=3,arrow='last',tags='map_marker')
        self.canvas.create_text(px,py-11,text='Go2',fill='#162538',font=('Noto Sans CJK SC',9,'bold'),tags='map_marker')

    def render(self):
        now=time.monotonic()
        width,height=self.canvas.winfo_width(),self.canvas.winfo_height()
        if not self.canvas.winfo_ismapped() or width<12 or height<12 or now-self.rendered<.12:return
        w,h=min(width,960),min(height,720)
        camera_live=self.camera_image is not None and now-self.camera_received<6
        key=(self.camera_mode,self.camera_token,camera_live,width,height) if self.camera_mode else (self.camera_mode,self.token,width,height,self.zoom,self.azimuth,self.elevation)
        if key!=self.key:
            self.canvas.delete('all');self.transform=None;rgb=None
            if self.camera_mode:
                if camera_live:
                    from PIL import Image
                    image=Image.fromarray(self.camera_image)
                    iw,ih=image.size;scale=min(w/iw,h/ih)
                    image=image.resize((max(1,int(iw*scale)),max(1,int(ih*scale))),Image.Resampling.BILINEAR)
                    rgb=np.asarray(image)
                else:self.canvas.create_text(width/2,height/2,text='等待同帧彩色与深度图',fill='#334155',width=max(20,width-20))
            elif self.points is not None:
                if self.mesh is None:
                    colors=self.colors
                    if self.view_evidence:
                        colors=direction_evidence_colors(self.view_counts if self.view_counts is not None else np.zeros(len(self.points),dtype=np.uint8))
                    self.mesh=observed_surface_mesh(self.points,colors,self.layers)
                rgb,self.transform=project_mesh(self.mesh,w,h,self.azimuth,self.elevation,self.zoom)
                self.raster_size=(w,h)
            else:self.canvas.create_text(width/2,height/2,text='等待建图',fill='#334155')
            if rgb is not None:
                ih,iw=rgb.shape[:2]
                self.photo=tk.PhotoImage(data=f'P6\n{iw} {ih}\n255\n'.encode()+rgb.tobytes(),format='PPM')
                self.canvas.create_image(width/2,height/2,image=self.photo)
            self.key=key;self.rendered=now
        if self.camera_mode:
            self.status.set('机器狗视角 · '+self.camera_label if camera_live else '机器狗视角 · 等待画面')
        else:
            self.draw_robot(width,height)
            if self.view_evidence and self.points is not None and now-self.received<12:
                self.status.set('灰 无相机记录 · 橙 单方向 · 绿 多方向' if self.view_counts is not None else '等待观测方向数据')
            else:
                self.status.set('三维地图 · 实测形状' if self.points is not None and now-self.received<12 else ('三维地图 · 暂无新帧' if self.points is not None else '三维地图 · 等待建图'))
