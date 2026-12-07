"""Metric sensor calculations shared by the live viewer and range verification."""
import math
import numpy as np


def rotation(quaternion):
    q = np.asarray(quaternion, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-8:
        raise ValueError('Invalid quaternion')
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def depth_array(message):
    if message.encoding != '32FC1' or message.width <= 0 or message.height <= 0:
        raise ValueError('Expected a nonempty depth image in metres (32FC1)')
    if message.step < message.width * 4 or message.step % 4:
        raise ValueError('Invalid depth row stride')
    if len(message.data) != message.step * message.height:
        raise ValueError('Depth image byte count does not match row stride')
    dtype = '>f4' if message.is_bigendian else '<f4'
    return np.frombuffer(bytes(message.data), dtype=dtype).reshape(message.height, message.step // 4)[:, :message.width]


def depth_points(message, camera_info, stride=4, return_pixels=False):
    """Measured optical XYZ from the idealized, undistorted simulation camera."""
    values=depth_array(message)
    if (camera_info.width,camera_info.height)!=(message.width,message.height) or camera_info.header.frame_id!=message.header.frame_id:
        raise ValueError('Depth image and calibration geometry do not match')
    k=np.asarray(camera_info.k,dtype=float).reshape(3,3)
    distortion=np.asarray(camera_info.d,dtype=float)
    if (not np.isfinite(k).all() or not np.isfinite(distortion).all() or np.any(np.abs(distortion)>1e-8)
            or k[0,0]<=0 or k[1,1]<=0 or not np.allclose(k[2],[0.,0.,1.]) or stride<1):
        raise ValueError('A valid undistorted optical calibration is required')
    if not np.any(np.isfinite(values)&(values>0)):
        raise ValueError('No valid depth measurements')
    z=values[::stride,::stride]
    v,u=np.mgrid[0:message.height:stride,0:message.width:stride]
    rays=np.stack((u,v,np.ones_like(u)),axis=-1)@np.linalg.inv(k).T
    measured=np.isfinite(z)&(z>0)
    if not np.any(measured):raise ValueError('No valid sampled depth measurements')
    points=rays[measured]*z[measured,None]
    return (points,v[measured],u[measured]) if return_pixels else points


def centre_depth(message, radius=4):
    values = depth_array(message)
    y, x = message.height // 2, message.width // 2
    roi = values[max(0,y-radius):y+radius+1, max(0,x-radius):x+radius+1]
    valid = roi[np.isfinite(roi) & (roi > 0)]
    # A lone valid pixel must not make an almost empty patch look trustworthy.
    return float(np.median(valid)) if len(valid) >= max(3, roi.size//2) else None


def body_points(points, transform):
    q, t = transform.rotation, transform.translation
    matrix = rotation((q.x, q.y, q.z, q.w))
    return np.asarray(points).reshape(-1, 3) @ matrix.T + (t.x, t.y, t.z)


def forward_clearance(points, half_width=.25, head_front=.333):
    """Body-forward clearance to the head envelope, in a displayed corridor.

    This is an observation of returns, not a guarantee that the path is free.
    No return (including the lidar's near blind zone) is reported as unknown.
    """
    p = np.asarray(points).reshape(-1, 3)
    keep = (np.isfinite(p).all(axis=1) & (p[:,0] > head_front)
            & (np.abs(p[:,1]) <= half_width) & (p[:,2] > -.15) & (p[:,2] < .75))
    selected = p[keep, 0]
    return float(np.percentile(selected, 5)-head_front) if len(selected) >= 3 else None


def plane_intersections(origin, directions, normal, offset):
    """Positive ray parameters at n.p=offset; directions need not be unit length.

    Camera directions (x/z,y/z,1) return optical Z; unit lidar rays return range.
    Parallel and backward intersections are invalid (NaN).
    """
    origin, directions, normal = map(np.asarray, (origin, directions, normal))
    denominator = directions @ normal
    values = np.full(denominator.shape, np.nan, dtype=float)
    np.divide(offset-normal @ origin, denominator, out=values, where=np.abs(denominator)>1e-9)
    values[values <= 0] = np.nan
    return values


def motion_metrics(start,end):
    """Compare relative displacement without confusing initial pose offsets."""
    values={}
    for source in ('odom','truth'):
        dx,dy=end[source+'_x']-start[source+'_x'],end[source+'_y']-start[source+'_y']
        heading=start[source+'_yaw']
        values[source+'_forward_m']=math.cos(heading)*dx+math.sin(heading)*dy
        values[source+'_lateral_m']=-math.sin(heading)*dx+math.cos(heading)*dy
        change=end[source+'_yaw']-heading
        values[source+'_yaw_rad']=math.atan2(math.sin(change),math.cos(change))
    values['distance_error_m']=abs(values['odom_forward_m']-values['truth_forward_m'])
    values['position_error_m']=math.hypot(values['odom_forward_m']-values['truth_forward_m'],
                                          values['odom_lateral_m']-values['truth_lateral_m'])
    change=values['odom_yaw_rad']-values['truth_yaw_rad']
    values['yaw_error_rad']=abs(math.atan2(math.sin(change),math.cos(change)))
    return values


def motion_sequence(profile='standard'):
    if profile == 'standard':
        return [('forward',3,.15,0), ('reverse',3,-.12,0),
                ('left',2,0,.25), ('right',2,0,-.25)]
    if profile == 'reverse-first':
        return [('reverse',4,-.10,0), ('right',3,0,-.20),
                ('forward',5,.12,0), ('left',3,0,.20)]
    raise ValueError('Unknown motion profile: '+str(profile))


def stream_timing(stamps):
    """Count distinct sensor instants; repeated messages are not new samples."""
    if len(stamps) < 2 or stamps[-1] <= stamps[0]:
        raise ValueError('Stream has no advancing interval')
    unique = len(set(stamps))
    elapsed = stamps[-1] - stamps[0]
    return {'messages': len(stamps), 'unique_messages': unique,
            'duplicate_timestamps': len(stamps)-unique,
            'sim_hz': (unique-1)/elapsed, 'message_hz': (len(stamps)-1)/elapsed}


def cumulative_motion_metrics(start, end, limit=None):
    if limit is not None and (not math.isfinite(limit) or limit <= 0):
        raise ValueError('Cumulative error limit must be finite and positive')
    values = motion_metrics(start, end)
    values['cumulative_drift_warning'] = values['position_error_m'] > .12
    values['scope'] = 'Cumulative endpoint diagnostic; phase thresholds do not certify precise positioning'
    if limit is not None:
        values['limit_m'] = limit
        values['within_limit'] = values['position_error_m'] <= limit
    return values
