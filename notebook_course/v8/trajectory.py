"""Teacher-owned checks for the original normalized quintic trajectory format.

No dynamics are implemented here: accepted coefficients go to the ROS traj_server.
"""
import hashlib
import json
import math
from pathlib import Path
import numpy as np

def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def coefficients(record):
    t = record.get('trajectory', record)
    times = np.asarray(t['time'], dtype=float)
    if times.ndim != 1 or not 1 <= len(times) <= 80 or not np.isfinite(times).all():
        raise ValueError('轨迹段数应为 1–80，时间必须有限')
    if (times < .05).any() or times.sum() > 60:
        raise ValueError('每段至少 0.05 s，总时长不得超过 60 s')
    if t['num_segment'] != len(times) or t['num_order'] != 5 or t['order'] != [5]*len(times):
        raise ValueError('使用原工程五次分段表示，段数和阶次必须一致')
    c = np.array([t['coef_'+a] for a in 'xyz'], dtype=float)
    if c.shape != (3, 6*len(times)) or not np.isfinite(c).all() or np.abs(c).max() > 1e6:
        raise ValueError('系数形状错误、非有限或超过数值上限')
    for key in ('start_yaw','final_yaw'):
        yaw=float(t.get(key, 0))
        if not math.isfinite(yaw) or abs(yaw) > 1e-10:
            raise ValueError('本次任务偏航参考固定为 0 rad')
    if float(t.get('mag_coeff', 1)) != 1:
        raise ValueError('mag_coeff 固定为 1；调整时间须同步调整轨迹')
    return times, c.reshape(3, len(times), 6).transpose(1,2,0)

def evaluate(record, elapsed):
    times, c = coefficients(record)
    ends = np.cumsum(times)
    stamps = np.atleast_1d(np.asarray(elapsed, dtype=float))
    result = []
    for stamp in stamps:
        i = min(int(np.searchsorted(ends, stamp, side='left')), len(times)-1)
        u = np.clip((stamp-(ends[i-1] if i else 0))/times[i], 0, 1)
        p = np.array([u**j for j in range(6)]) @ c[i]
        v = np.array([0]+[j*u**(j-1)/times[i] for j in range(1,6)]) @ c[i]
        a = np.array([0,0]+[j*(j-1)*u**(j-2)/times[i]**2 for j in range(2,6)]) @ c[i]
        if stamp < 0 or stamp > ends[-1]:
            v = np.zeros(3); a = np.zeros(3)
        result.append(np.r_[p,v,a])
    return np.array(result)

def split(points):
    level = np.array(points, copy=True)
    left = [level[0]]; right = [level[-1]]
    while len(level)>1:
        level = (level[:-1]+level[1:])/2
        left.append(level[0]);right.append(level[-1])
    return np.array(left),np.array(right[::-1])

def norm_bound(points, limit, depth=10):
    if np.linalg.norm(points,axis=1).max() <= limit+2e-5:
        return True
    if np.linalg.norm(points[[0,-1]],axis=1).max() > limit+2e-5 or depth == 0:
        return False
    l,r = split(points)
    return norm_bound(l,limit,depth-1) and norm_bound(r,limit,depth-1)

def norm_upper_bound(points, depth=3):
    """Continuous norm upper bound; depth limits cost, not accepted speed."""
    if depth==0:
        return float(np.linalg.norm(points,axis=1).max())
    left,right=split(points)
    return max(norm_upper_bound(left,depth-1),norm_upper_bound(right,depth-1))

def curve_free(points, spec, margin=.4, depth=16):
    low,high = points.min(axis=0),points.max(axis=0)
    size = np.asarray(spec['size'])
    lower = np.array([-size[0]/2,-size[1]/2,0])+margin
    upper = np.array([size[0]/2,size[1]/2,size[2]])-margin
    in_bounds = np.all(low >= lower) and np.all(high <= upper)
    separated = all(np.any(high < np.asarray(box[0])-margin) or
                    np.any(low > np.asarray(box[1])+margin) for box in spec['boxes'])
    if in_bounds and separated:
        return True
    if depth == 0:
        return False
    # Endpoints outside the free set cannot be repaired by subdivision.
    for point in points[[0,-1]]:
        if np.any(point < lower) or np.any(point > upper):return False
        if any(np.all(point >= np.asarray(b[0])-margin) and np.all(point <= np.asarray(b[1])+margin) for b in spec['boxes']):return False
    l,r = split(points)
    return curve_free(l,spec,margin,depth-1) and curve_free(r,spec,margin,depth-1)

def validate(record, spec, map_sha256=None):
    """Check executable geometry and safety, without chapter-specific speed caps.

    Chapter 02's educational 3 m/s and 2 m/s² requirements are checked separately
    by ``grade_chapter02``. Higher finite targets remain available in 03/04;
    successful original-ROS flight is still required by their assessment.
    """
    times, c = coefficients(record)
    if map_sha256 is not None and record.get('map_sha256') != map_sha256:
        raise ValueError('轨迹不属于当前地图版本，请重新生成')
    previous = None
    speed_bound=acceleration_bound=0.
    for i,(duration,polynomial) in enumerate(zip(times,c)):
        p = np.array([sum(polynomial[k]*math.comb(j,k)/math.comb(5,k)
                          for k in range(j+1)) for j in range(6)])
        v = 5*np.diff(p,axis=0)/duration
        a = 4*np.diff(v,axis=0)/duration
        if not all(np.isfinite(curve).all() for curve in (p,v,a)):
            raise ValueError('第 %d 段的位置或导数非有限' % (i+1))
        speed_bound=max(speed_bound,norm_upper_bound(v))
        acceleration_bound=max(acceleration_bound,norm_upper_bound(a))
        if not curve_free(p,spec):
            raise ValueError('第 %d 段无法证明连续轨迹安全（含 0.40 m 净空）' % (i+1))
        if previous is not None and max(np.linalg.norm(x[0]-y[-1]) for x,y in zip((p,v,a),previous)) > 2e-5:
            raise ValueError('第 %d 段连接处位置/速度/加速度不连续' % (i+1))
        if i==0 and (np.linalg.norm(p[0]-spec['start'])>.02 or np.linalg.norm(v[0])>2e-5 or np.linalg.norm(a[0])>2e-5):
            raise ValueError('起点或静止起飞边界不匹配')
        previous=(p,v,a)
    if np.linalg.norm(p[-1]-spec['goal'])>.02 or np.linalg.norm(v[-1])>2e-5 or np.linalg.norm(a[-1])>2e-5:
        raise ValueError('终点或静止到达边界不匹配')
    return dict(status='passed',segments=len(times),duration_s=float(times.sum()),
                continuous_safety=True,c2_continuity=True,clearance_margin_m=.4,
                speed_upper_bound_mps=speed_bound,acceleration_upper_bound_mps2=acceleration_bound,
                derivative_bound_method='Bernstein convex hull after 3 dyadic subdivisions',
                global_motion_caps_enforced=False)

def rescale(record, factor):
    """Positive finite retiming; validate the result before executing it."""
    return rescale_unchecked(record, factor)

def rescale_unchecked(record, factor):
    """Uniform retiming only; caller must subsequently validate duration and bounds."""
    try:
        valid=not isinstance(factor,bool) and math.isfinite(factor) and factor>0
    except (TypeError,OverflowError):
        valid=False
    if not valid:
        raise ValueError('时间倍率必须为有限正数')
    result=json.loads(json.dumps(record,allow_nan=False))
    target=result.get('trajectory',result)
    target['time']=[x*factor for x in target['time']]
    result['duration_s']=sum(target['time'])
    return result

def bernstein_segments(record):
    times, power = coefficients(record)
    points = [np.array([sum(polynomial[k]*math.comb(j,k)/math.comb(5,k)
                           for k in range(j+1)) for j in range(6)]) for polynomial in power]
    return times, points

def derivative_bounds(record, order):
    """Certified upper norm bounds, using Bernstein hulls, not sampled peaks."""
    if order not in (1, 2, 3):
        raise ValueError('导数阶次应为 1、2 或 3')
    times, segments = bernstein_segments(record)
    bounds = []
    for duration, points in zip(times, segments):
        for degree in range(5, 5-order, -1):
            points = degree*np.diff(points, axis=0)/duration
        bounds.append(norm_upper_bound(points,depth=8))
    return dict(order=order, upper_bound=max(bounds), segment_upper_bounds=bounds,
                method='Bernstein convex hull after 8 dyadic subdivisions')

def line_free(start, end, spec, margin=.4):
    """Exact segment/AABB separation, including map boundary and body clearance."""
    size = np.asarray(spec['size'], dtype=float)
    lower = np.array([-size[0]/2, -size[1]/2, 0])+margin
    upper = np.array([size[0]/2, size[1]/2, size[2]])-margin
    if any(np.any(p < lower) or np.any(p > upper) for p in (start, end)):
        return False
    delta = end-start
    for box in spec['boxes']:
        low, high = np.asarray(box[0])-margin, np.asarray(box[1])+margin
        lo, hi = 0., 1.
        for axis in range(3):
            if abs(delta[axis]) < 1e-14:
                if start[axis] < low[axis] or start[axis] > high[axis]:
                    lo, hi = 1., 0.; break
            else:
                a, b = sorted(((low[axis]-start[axis])/delta[axis], (high[axis]-start[axis])/delta[axis]))
                lo, hi = max(lo, a), min(hi, b)
        if lo <= hi:
            return False
    return True

def grade_chapter02(record, spec, *, map_sha256=None, flight_result=None):
    """Check path, continuity, motion bounds, safety and the ROS flight."""
    from .contract import CHAPTER02_ITEMS, complete_chapter02
    checks = {name: dict(status='failed',
                        reason='尚未通过独立检查') for name in CHAPTER02_ITEMS}
    def mark(name, passed, reason, **evidence):
        checks[name].update(status='passed' if passed else 'failed',
                            reason=reason, evidence=evidence)
    if not isinstance(record, dict) or (map_sha256 is not None and record.get('map_sha256') != map_sha256):
        for item in checks.values():item['reason']='轨迹记录格式错误或地图版本不匹配'
        return complete_chapter02(checks, flight_result)
    try:
        path = np.asarray(record.get('astar_path', []), dtype=float)
        valid = (path.ndim == 2 and path.shape[1] == 3 and 2 <= len(path) <= 10000 and
                 np.isfinite(path).all())
        endpoints = valid and max(np.linalg.norm(path[0]-spec['start']), np.linalg.norm(path[-1]-spec['goal'])) <= .02
        safe = endpoints and all(line_free(a, b, spec) for a,b in zip(path[:-1], path[1:]))
        mark('path_valid', bool(safe), '实际搜索折线连接固定起终点，逐线段安全' if safe else
             '实际 astar_path 缺失、非有限、端点偏差超过 0.02 m 或折线碰撞/越界',
             points=len(path) if path.ndim else 0, endpoint_tolerance_m=.02, clearance_m=.4)
    except (ValueError, TypeError, KeyError) as error:
        mark('path_valid', False, '无法读取实际搜索折线：'+str(error))
    try:
        times, points = bernstein_segments(record)
    except (ValueError, TypeError, KeyError, OverflowError) as error:
        for name in ('continuity', 'motion_bounds', 'trajectory_safety'):
            mark(name, False, '多项式格式无效：'+str(error))
        return complete_chapter02(checks, flight_result)
    segments=[]
    for duration, p in zip(times, points):
        v=5*np.diff(p,axis=0)/duration; a=4*np.diff(v,axis=0)/duration
        segments.append((p,v,a))
    endpoint_error=max(np.linalg.norm(segments[0][0][0]-spec['start']),
                       np.linalg.norm(segments[-1][0][-1]-spec['goal']))
    boundary_error=max(np.linalg.norm(segment[order][index])
                       for segment,index in ((segments[0],0),(segments[-1],-1)) for order in (1,2))
    join_error=max([0.]+[float(np.linalg.norm(left[o][-1]-right[o][0]))
                        for left,right in zip(segments[:-1],segments[1:]) for o in range(3)])
    continuous=endpoint_error<=.02 and boundary_error<=2e-5 and join_error<=2e-5
    mark('continuity', bool(continuous), '端点和 C2 连续性满足要求' if continuous else '端点、静止边界或 C2 连续性不满足要求',
         endpoint_error_m=float(endpoint_error), boundary_derivative_error=float(boundary_error),
         maximum_join_error=float(join_error), endpoint_tolerance_m=.02, derivative_tolerance=2e-5)
    limits=json.loads(Path(__file__).with_name('rules.json').read_text())['chapter02_motion_bounds']
    maximum_v=limits['maximum_velocity_mps'];maximum_a=limits['maximum_acceleration_mps2']
    motion=all(norm_bound(v,maximum_v) and norm_bound(a,maximum_a) for _,v,a in segments)
    mark('motion_bounds', bool(motion), '连续速度和加速度满足第二章基础上限' if motion else
         '无法证明整段速度≤%g m/s、加速度≤%g m/s²（第二章基础要求）'%(maximum_v,maximum_a),
         maximum_velocity_mps=maximum_v, maximum_acceleration_mps2=maximum_a, numerical_tolerance=2e-5)
    safe=all(curve_free(p,spec) for p in points)
    mark('trajectory_safety', bool(safe), '连续参考轨迹具有 0.40 m 净空' if safe else '无法证明连续参考轨迹无碰撞且不越界',
         clearance_m=.4, method='continuous Bernstein hull subdivision')
    return complete_chapter02(checks, flight_result)
