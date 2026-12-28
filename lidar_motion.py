"""Express one rotating LiDAR sweep in the scanner frame at its midpoint.

Only the ROS mapping input changes individual rays. Navigation and display
share the acquisition midpoint. Collision checks retain the raw returns.
"""
from bisect import bisect_right
import math


def missed_odometry(rows, previous, latest):
    """Accept only ordered, bounded history strictly between two delivered poses."""
    if not rows or not previous or not latest or not isinstance(rows, list) or len(rows)>5:
        return ()
    samples = []
    for row in rows:
        if not isinstance(row, list) or len(row)!=5:
            return ()
        stamp, online, *pose = row
        if (type(stamp) is not int or not previous < stamp < latest or latest-stamp > 200
                or type(online) is not bool or not all(type(v) in (float,int) and math.isfinite(v) for v in pose)):
            return ()
        samples.append(dict(odom_stamp_ms=stamp, wheels_online=online, odom_pose=pose))
        previous=stamp
    return tuple(samples)


def _samples(history):
    for epoch, packet in history:
        for prior in packet.get('_missed_odometry', ()):
            yield epoch,prior
        yield epoch,packet


def motion_window(history, ticket, middle_ms, period):
    """Copy a short, contiguous odometry window from the current session."""
    half = period * 500
    rows = []
    for epoch, m in _samples(history):
        stamp = m.get('odom_stamp_ms')
        pose = m.get('odom_pose')
        if epoch != ticket or not stamp or not m.get('wheels_online') or not pose:
            rows.clear()
            continue
        dt = stamp - middle_ms
        if dt < -half - 65:
            continue
        if rows and dt == rows[-1][0]:
            continue
        if rows and dt < rows[-1][0]:
            rows.clear()
        rows.append((dt, *pose))
        if dt >= half:
            break
    return rows


def _at(rows, times, t):
    i = min(len(rows)-1, max(1, bisect_right(times,t)))
    a, b = rows[i-1], rows[i]
    u = (t-a[0])/(b[0]-a[0])
    return (a[1]+u*(b[1]-a[1]), a[2]+u*(b[2]-a[2]),
            a[3]+u*math.remainder(b[3]-a[3],math.tau))


def midpoint_odom(rows):
    """Bracket the sweep in one continuous wheel history. Never extrapolate."""
    for a,b in zip(rows,rows[1:]):
        if not a[0] <= 0 <= b[0]:
            continue
        dt = b[0]-a[0]
        # Up to three nominal 25 ms samples plus scheduling jitter. This
        # bound applies only to the midpoint, never to beam deskew.
        if (not 0 < dt <= 80 or any(len(r) != 4 or
                not all(math.isfinite(x) for x in r) for r in (a,b))
                or math.hypot(b[1]-a[1],b[2]-a[2]) > .001*dt
                or abs(math.remainder(b[3]-a[3],math.tau)) > .004*dt):
            return None
        return _at((a,b),(a[0],b[0]),0.)
    return None


def deskew(scan, mount):
    """Return a new list or None to use the entire original sweep unchanged.

    Use the index in the unfiltered SDK packet, including masked and empty
    slots. Neighbors across the forward seam are almost a revolution apart.
    """
    rows = scan.get('motion')
    slots = scan.get('slots')
    count = scan.get('slot_count')
    period = scan.get('period')
    points = scan['points']
    if (not rows or len(rows) < 3 or not slots or len(slots) != len(points)
            or type(count) is not int or not 0 < count <= 8192
            or not period or not .06 <= period <= .14):
        return None
    half = period * 500
    if any(len(r) != 4 or not all(math.isfinite(v) for v in r) for r in rows):
        return None
    times = [r[0] for r in rows]
    if times[0] > -half or times[-1] < max(0.,half-30):
        return None
    for a,b in zip(rows,rows[1:]):
        dt = b[0]-a[0]
        if (not 0 < dt <= 60 or math.hypot(b[1]-a[1],b[2]-a[2]) > .001*dt
                or abs(math.remainder(b[3]-a[3],math.tau)) > .004*dt):
            return None
    # The final pose may not have arrived yet. Extend by at most 30 ms
    # and only during steady motion. Never stall the raw publisher to wait.
    if times[-1] < half:
        def velocity(a,b):
            dt = (b[0]-a[0])*.001
            return ((b[1]-a[1])/dt, (b[2]-a[2])/dt,
                    math.remainder(b[3]-a[3],math.tau)/dt)
        a,b,c = rows[-3:]
        prev,last = velocity(a,b),velocity(b,c)
        if math.dist(prev[:2],last[:2]) > .08 or abs(prev[2]-last[2]) > .15:
            return None
    x,y,h = _at(rows,times,0.)
    # Avoid moving bins on a parked scanner due to sub-millimeter drift.
    if all(math.hypot(u-x,v-y)<.001 and abs(math.remainder(w-h,math.tau))<.001
           for _,u,v,w in rows):
        return None
    yaw = math.radians(mount['yaw_deg'])
    cx,sy = math.cos(h+yaw),math.sin(h+yaw)
    def origin(u,v,w):
        c,s = math.cos(w),math.sin(w)
        return u+c*mount['x']-s*mount['y'],v+s*mount['x']+c*mount['y']
    mx,my = origin(x,y,h)
    result = []
    prev = -1
    for slot,(bearing,r,q) in zip(slots,points):
        if type(slot) is not int or not prev < slot < count:
            return None
        prev = slot
        phase = slot/count
        # A partial revolution or a different slot order cannot supply timing.
        sdk_angle = -bearing if mount['inverted'] else bearing
        if abs(math.remainder(sdk_angle-360*phase,360)) > 12:
            return None
        u,v,w = _at(rows,times,(phase-.5)*period*1000)
        px,py = origin(u,v,w)
        dx,dy = px-mx,py-my
        a = w-h-math.radians(bearing)
        rx = cx*dx+sy*dy+r*math.cos(a)
        ry = -sy*dx+cx*dy+r*math.sin(a)
        result.append(((-math.degrees(math.atan2(ry,rx)))%360, math.hypot(rx,ry),q))
    return result
