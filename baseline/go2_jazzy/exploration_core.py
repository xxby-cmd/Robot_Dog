"""Frontiers in measured free space, with conservative reachable approach poses.

No ROS actions, truth poses, map writes, or movement commands live here.
"""
from collections import deque
import heapq
import hashlib
import math
import numpy as np
from navigation_core import map_yaw, world_to_cell, clear_goal


def positive(value):
    value=float(value)
    if not math.isfinite(value) or value<=0:raise ValueError('请输入大于零的有限数值')
    return value


def map_signature(grid):
    info=grid.info
    return (info.width,info.height,info.resolution,info.origin.position.x,info.origin.position.y,
            map_yaw(info),hashlib.blake2b(np.asarray(grid.data,dtype=np.int16).tobytes(),digest_size=16).digest())


def cell_world(col,row,info,step=1):
    a,b=(col+.5)*info.resolution*step,(row+.5)*info.resolution*step
    angle=map_yaw(info);c,s=math.cos(angle),math.sin(angle)
    return info.origin.position.x+c*a-s*b,info.origin.position.y+s*a+c*b


def known_area(grid,center,radius):
    info=grid.info
    if info.width*info.height>2_000_000:raise ValueError('地图过大，请缩小本轮探索范围后另行评估')
    data=np.asarray(grid.data,dtype=np.int16).reshape(info.height,info.width)
    rows,cols=np.indices(data.shape);angle=map_yaw(info);c,s=math.cos(angle),math.sin(angle)
    a,b=(cols+.5)*info.resolution,(rows+.5)*info.resolution
    x=info.origin.position.x+c*a-s*b;y=info.origin.position.y+s*a+c*b
    return float(np.count_nonzero((data>=0)&((x-center[0])**2+(y-center[1])**2<=radius**2))*info.resolution**2)


def known_navigation_cost(costmap,x,y):
    if costmap is None:return False
    try:col,row=world_to_cell(x,y,costmap.info)
    except ValueError:return False
    value=costmap.data[row*costmap.info.width+col]
    return 0<=value<=70



def visible_unknown_cells(raw,row,col,resolution,max_range=4.,ray_count=180,scope=None):
    """Count first unknown cells visible through measured free space.

    Stop each ray at first obstacle or unknown; unknown is potential information,
    not inferred free space. The result is a viewpoint ranking heuristic only.
    """
    angles=np.linspace(0,2*math.pi,ray_count,endpoint=False)
    steps=np.arange(resolution,max_range+resolution/2,resolution)/resolution
    yy=np.floor(row+.5+np.sin(angles)[:,None]*steps).astype(np.int64)
    xx=np.floor(col+.5+np.cos(angles)[:,None]*steps).astype(np.int64)
    h,w=raw.shape
    inside=(yy>=0)&(yy<h)&(xx>=0)&(xx<w)
    values=raw[np.clip(yy,0,h-1),np.clip(xx,0,w-1)]
    stop=(~inside)|(values<0)|(values>=50)
    any_stop=stop.any(axis=1);first=stop.argmax(axis=1);rays=np.arange(ray_count)
    visible=any_stop&inside[rays,first]&(values[rays,first]<0)
    if scope is not None:visible&=scope[np.clip(yy[rays,first],0,h-1),np.clip(xx[rays,first],0,w-1)]
    return len(np.unique(np.column_stack((yy[rays[visible],first[visible]],xx[rays[visible],first[visible]])),axis=0))



def search_frontiers(grid,pose,center,radius,excluded=(),max_step=2.5,costmap=None,policy='coverage'):
    """Return ranked approach goals; unknown space is never traversable.

    Use the real inflated Nav2 costmap as the footprint authority,
    flood known centers without diagonal corner cutting, then associate
    them with connected measured-free/unknown boundary clusters.
    """
    radius=positive(radius);info=grid.info;res=positive(info.resolution)
    if info.width*info.height>2_000_000:raise ValueError('地图过大，暂不自动探索')
    raw=np.asarray(grid.data,dtype=np.int16).reshape(info.height,info.width)
    if costmap is None:return {'goals':[],'frontiers':0,'reason':'等待实际导航代价地图'}
    step=1;r=res
    # The mission already forbids leaving this circle. Restrict temporary
    # arrays/search to its grid bounding box, plus the existing association
    # wavefront's 1.8 m halo and its last expansion step.
    # Retain original grid coordinates: no resampling or occupancy edits.
    angle=map_yaw(info);c,s=math.cos(angle),math.sin(angle)
    dx,dy=center[0]-info.origin.position.x,center[1]-info.origin.position.y
    col=(c*dx+s*dy)/r;row=(-s*dx+c*dy)/r;reach=radius/r
    halo=math.ceil(1.8/r)+2
    left=max(0,math.floor(col-reach)-halo);right=min(info.width,math.ceil(col+reach)+halo)
    top=max(0,math.floor(row-reach)-halo);bottom=min(info.height,math.ceil(row+reach)+halo)
    if left>=right or top>=bottom:
        return {'goals':[],'frontiers':0,'reason':'本轮探索范围与地图没有重叠'}
    raw=raw[top:bottom,left:right];h,w=raw.shape
    free=(raw>=0)&(raw<50);unknown=raw<0
    rows,cols=np.indices((h,w));rows+=top;cols+=left
    a,b=(cols+.5)*r,(rows+.5)*r
    wx=info.origin.position.x+c*a-s*b;wy=info.origin.position.y+s*a+c*b
    region=(wx-center[0])**2+(wy-center[1])**2<=max(0.,radius-.65)**2
    ci=costmap.info;cr=positive(ci.resolution);ca,sa=math.cos(map_yaw(ci)),math.sin(map_yaw(ci))
    xx,yy=wx-ci.origin.position.x,wy-ci.origin.position.y
    cc=np.floor((ca*xx+sa*yy)/cr).astype(np.int64);rr=np.floor((-sa*xx+ca*yy)/cr).astype(np.int64)
    inside=(cc>=0)&(rr>=0)&(cc<ci.width)&(rr<ci.height)
    costs=np.asarray(costmap.data,dtype=np.int16).reshape(ci.height,ci.width)
    values=costs[np.clip(rr,0,ci.height-1),np.clip(cc,0,ci.width-1)]
    # Nav2 owns footprint inflation. Do not duplicate it by declaring every
    # unknown cell around a known center to be a solid wall. Unknown centers
    # remain blocked, and no occupancy data is changed by the explorer.
    safe=free&inside&(values>=0)&(values<=70)&region
    pc,pr=world_to_cell(pose[0],pose[1],info)
    pc-=left;pr-=top
    if not(0<=pr<h and 0<=pc<w) or not safe[pr,pc]:
        return {'goals':[],'frontiers':0,'bootstrap_needed':True,'reason':'当前位置尚未被导航地图确认可通行'}
    distance=np.full((h,w),np.inf);distance[pr,pc]=0.;parents={};heap=[(0.,pr,pc)]
    while heap:
        cost,y,x=heapq.heappop(heap)
        if cost!=distance[y,x]:continue
        for dy,dx in ((0,1),(1,0),(0,-1),(-1,0),(1,1),(1,-1),(-1,1),(-1,-1)):
            yy,xx=y+dy,x+dx
            if not(0<=yy<h and 0<=xx<w) or not safe[yy,xx]:continue
            if dx and dy and not(safe[y,xx] and safe[yy,x]):continue
            candidate=cost+math.hypot(dx,dy)*r
            if candidate<distance[yy,xx]:
                distance[yy,xx]=candidate;parents[(yy,xx)]=(y,x);heapq.heappush(heap,(candidate,yy,xx))
    adjacent=np.zeros_like(free)
    adjacent[1:]|=unknown[:-1];adjacent[:-1]|=unknown[1:]
    adjacent[:,1:]|=unknown[:,:-1];adjacent[:,:-1]|=unknown[:,1:]
    scope=(wx-center[0])**2+(wy-center[1])**2<=radius**2
    boundary=free&adjacent&scope
    labels=np.full((h,w),-1,dtype=np.int32);clusters=[]
    for y,x in zip(*np.nonzero(boundary)):
        if labels[y,x]>=0:continue
        label=len(clusters);points=[];todo=deque([(int(y),int(x))]);labels[y,x]=label
        while todo:
            yy,xx=todo.popleft();points.append((yy,xx))
            for dy in (-1,0,1):
                for dx in (-1,0,1):
                    y2,x2=yy+dy,xx+dx
                    if 0<=y2<h and 0<=x2<w and boundary[y2,x2] and labels[y2,x2]<0:
                        labels[y2,x2]=label;todo.append((y2,x2))
        clusters.append(points)
    # Multi-source wavefront associates inset free centers with a frontier.
    nearest=labels.copy();depth=np.full((h,w),np.inf);queue=deque()
    for y,x in zip(*np.nonzero(boundary)):depth[y,x]=0.;queue.append((int(y),int(x)))
    while queue:
        y,x=queue.popleft()
        if depth[y,x]>1.8:continue
        for dy,dx in ((0,1),(1,0),(0,-1),(-1,0)):
            yy,xx=y+dy,x+dx
            if 0<=yy<h and 0<=xx<w and free[yy,xx] and not math.isfinite(depth[yy,xx]):
                depth[yy,xx]=depth[y,x]+r;nearest[yy,xx]=nearest[y,x];queue.append((yy,xx))
    if policy not in ('coverage','legacy'):raise ValueError('Unknown frontier policy')
    ranked={}
    for y,x in zip(*np.nonzero(safe&np.isfinite(distance)&(depth>=r)&(depth<=1.2))):
        label=int(nearest[y,x])
        if label<0 or len(clusters[label])*r<(.4 if policy=='legacy' else .15) or distance[y,x]<(.9 if policy=='legacy' else .45):continue
        gx,gy=float(wx[y,x]),float(wy[y,x])
        if any(math.hypot(gx-ex,gy-ey)<.8 for ex,ey in excluded):continue
        score=float(distance[y,x])+.8*abs(math.atan2(math.sin(math.atan2(gy-pose[1],gx-pose[0])-pose[2]),math.cos(math.atan2(gy-pose[1],gx-pose[0])-pose[2]))) - .3*math.log1p(len(clusters[label])*r)+.4*float(depth[y,x])
        if policy=='legacy':
            if label not in ranked or score<ranked[label][0][0]:ranked[label]=[(score,int(y),int(x))]
        else:ranked.setdefault(label,[]).append((score,int(y),int(x)))

    def approach(label,row):
        score,y,x=row
        dest=(y,x);path=[dest]
        while path[-1] in parents:path.append(parents[path[-1]])
        path.reverse();y,x=next((cell for cell in reversed(path) if distance[cell]<=max_step),path[0])
        gx,gy=cell_world(x+left,y+top,info,step)
        if math.hypot(gx-pose[0],gy-pose[1])<(.5 if policy=='legacy' else .35) or any(math.hypot(gx-ex,gy-ey)<.8 for ex,ey in excluded):return None
        frontier=clusters[label];fy,fx=min(frontier,key=lambda cell:(cell[0]-dest[0])**2+(cell[1]-dest[1])**2)
        tx,ty=cell_world(fx+left,fy+top,info,step)
        if not known_navigation_cost(costmap,gx,gy):return None
        return {'target':(gx,gy,math.atan2(gy-pose[1],gx-pose[0])),'frontier':(tx,ty),
                'boundary_m':len(frontier)*r,'route_m':float(distance[y,x]),'score':score},(y,x)

    if policy=='legacy':
        goals=[]
        for label,rows in sorted(ranked.items(),key=lambda item:item[1][0][0]):
            result=approach(label,rows[0])
            if result is not None:goals.append(result[0])
        return {'goals':goals[:12],'frontiers':len(clusters),'reason':'本轮范围内没有可达的新边界' if not goals else ''}

    # Keep several spatially distinct observation poses for a cluster. A
    # clipped waypoint may be excluded even when the original destination is
    # not; try other approaches rather than discarding the whole frontier.
    def candidates(min_boundary,min_distance):
        provisional=[];buckets={}
        for label,rows in ranked.items():
            if len(clusters[label])*r<min_boundary:continue
            sectors={}
            for row in sorted(rows):
                if distance[row[1],row[2]]<min_distance:continue
                # A long connected frontier can wrap around a room. Preserve
                # diverse directions instead of spending every attempt on one
                # end whose clipped waypoint may be excluded.
                direction=math.atan2(row[1]-pr,row[2]-pc)
                sector=int((direction+math.pi)/(2*math.pi)*12)%12
                chosen=sectors.setdefault(sector,[])
                if len(chosen)>=3:continue
                if any(math.hypot(row[1]-q[1],row[2]-q[2])*r<.55 for q in chosen):continue
                chosen.append(row)
                result=approach(label,row)
                if result is not None:
                    goal,cell=result
                    gx,gy=goal['target'][:2]
                    bx,by=math.floor(gx/.35),math.floor(gy/.35)
                    nearby=[other for dy in (-1,0,1) for dx in (-1,0,1)
                            for other in buckets.get((bx+dx,by+dy),())]
                    if not any(math.dist((gx,gy),other)<.35 for other in nearby):
                        provisional.append((goal,cell))
                        buckets.setdefault((bx,by),[]).append((gx,gy))
        # Evaluate bounded number of alternatives, nearest baseline score first.
        goals=[]
        for goal,(y,x) in sorted(provisional,key=lambda v:v[0]['score'])[:80]:
            gain=visible_unknown_cells(raw,y,x,r,scope=scope)
            goal['visible_unknown_cells']=gain
            goal['score']=float(goal['score']-.70*math.log1p(gain))
            goals.append(goal)
        return sorted(goals,key=lambda g:g['score'])[:12]

    goals=candidates(.4,.9)
    small=False
    if not goals:
        # A small dead corner is a useful fallback only after normal boundaries
        # are exhausted; preserve the same reachable-center and cost checks.
        goals=[g for g in candidates(.15,.45) if g['visible_unknown_cells']>=2]
        small=bool(goals)
    reason='' if goals else ('仍有未知边界，但目前没有安全可达的观察点' if clusters else '本轮范围内没有新的未知边界')
    return {'goals':goals,'frontiers':len(clusters),'reason':reason,
            'unreachable_remaining':bool(clusters and not goals),'small_frontier_fallback':small}
