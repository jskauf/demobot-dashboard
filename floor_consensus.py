"""Reconcile a fresh, independent surrounding grid with two saved revisions.

Only a globally unique full AND distant fit against a pinned ancestor may
propose a position. The actual loaded graph and fresh observations get vetoes.
"""
from dataclasses import dataclass
import math
import time

import numpy as np
from scipy.optimize import minimize
from map_alignment import (DenseMatch, align_grids, check_wall_pose, rotation, sectors,
                           wall_distances, wall_points)
from map_library import AlignmentInvalidated, NeedsSeed, nearby
from map_matching import scan_points
from wall_check import wall_check


@dataclass(frozen=True)
class FloorMatch(DenseMatch):
    reference: dict
    walls: np.ndarray
    distant: np.ndarray
    local: tuple = ()

    def verify_transform(self, current, scan, geometry, pose):
        """The turn fixes the global location. Karto fits its first narrow
        view locally. Check that refinement against predictions frozen on
        both maps before deserialization, then validate on unseen raw rays.
        """
        if self.corroborates(current,scan,geometry,pose):
            return True
        if (len(self.local)!=2 or not nearby(self.pose,pose,.10,.08) or
                not all(nearby(pose,q,.04,.025) for q in self.local)):
            return False
        for g in (self.reference,current):
            if not free(g,pose):
                return False
            view=wall_check(g,scan,geometry,pose)
            if view['state']!='agree' or view['median']>.08:
                return False
        return True

    def supports(self, current, pose):
        if not nearby(pose,self.pose,.08,.055):
            return False
        for g in (self.reference,current):
            x,y = np.floor(((np.asarray(pose[:2])-g['origin'][:2]) @
                            rotation(-g['origin'][2]))/g['res']).astype(int)
            h,w = g['free'].shape
            if not (0<=x<w and 0<=y<h and g['free'][y,x] and
                    check_wall_pose(g,self.walls,pose) and check_wall_pose(g,self.distant,pose)):
                return False
        return True

    def corroborates(self, current, scan, geometry, pose):
        return (self.supports(current,pose) and
                all(wall_check(g,scan,geometry,pose)['state']=='agree'
                    for g in (self.reference,current)))


def free(g,pose):
    x,y = np.floor(((np.asarray(pose[:2])-g['origin'][:2]) @
                    rotation(-g['origin'][2]))/g['res']).astype(int)
    h,w = g['free'].shape
    return 0<=x<w and 0<=y<h and g['free'][y,x]


def predict_local(grids, front, anchor):
    # Independent fits to the first six raw frames only. Require wall
    # support at both short and long range. Never optimize on the ROS result.
    far=np.linalg.norm(front,axis=1)>=2.
    if min(far.sum(),(~far).sum())<60:
        return ()
    poses=[]
    for grid in grids:
        def loss(q):
            return -np.maximum(0,1-wall_distances(grid,front,q)/.12).mean()
        simplex=np.vstack([anchor,np.asarray(anchor)+np.diag([.04,.04,.012])])
        fit=minimize(loss,anchor,method='Nelder-Mead',options={'initial_simplex':simplex,'maxiter':110})
        q=fit.x.tolist()
        q[2]=math.remainder(q[2],math.tau)
        if (not nearby(q,anchor,.14,.08) or not free(grid,q) or -fit.fun<.40
                or (poses and not nearby(q,poses[0],.04,.025))):
            return ()
        d=wall_distances(grid,front,q)
        if any(np.maximum(0,1-d[ix]/.12).mean()<.35 for ix in (far,~far)):
            return ()
        poses.append(q)
    return tuple(poses)


def resolve(reference, current, live, origin, fresh, deadline, instance, odom):
    # A turn cloud contains only the nine actual stopped views. A grid
    # instead must come from the independent graph before any map load.
    if 'turn_points' not in live and any(
            np.array_equal(g['distance'], live['distance']) for g in (reference,current)):
        raise NeedsSeed('An independent live map is required')
    pts = wall_points(live,origin)
    far = pts[np.linalg.norm(pts,axis=1)>=2.]
    if len(pts)<200 or len(far)<120 or sectors(pts)<7 or sectors(far)<6:
        raise NeedsSeed('Need a complete surrounding view')
    seed = align_grids(reference,live,origin,deadline)
    second = align_grids(reference,live,origin,deadline,distant_only=True)
    if not nearby(seed,second,.08,.055):
        raise NeedsSeed('Full and distant positions disagree')
    used=set()
    def read():
        if time.monotonic()>=deadline:
            raise AlignmentInvalidated('Parked comparison expired')
        s,geom=fresh()
        if s['id'] in used:
            raise AlignmentInvalidated('Repeated scan in floor comparison')
        used.add(s['id'])
        rays=scan_points(s,geom,degrees_per_bin=.5)
        if len(rays)<60 or sectors(rays)<3:
            raise NeedsSeed('Need distributed fresh returns')
        return s,geom,rays
    front = np.vstack([read()[2] for _ in range(6)])
    def scores(rays,g,q):
        d=wall_distances(g,rays,q)
        return (np.mean(d<=.12),np.maximum(0,1-d/.12).mean())
    def cost(a):
        if np.linalg.norm(a[:2])>.10 or abs(a[2])>.055:
            return 10.
        q = np.asarray(seed)+a
        full=np.array([scores(pts,g,q) for g in (reference,current)])
        near=np.array([scores(front,g,q) for g in (reference,current)])
        # Balance the weakest view. A large front cluster must never drag
        # a good surrounding-wall match into another location.
        return (-min(full[:,0].min(),near[:,0].min()) +
                3*max(0,.41-full[:,1].min())-.2*(full[:,1].mean()+near[:,1].mean()))
    candidates=[]
    for start in (np.zeros(3),np.array([0,.02,0]),np.array([0,-.02,0])):
        if time.monotonic()>=deadline:raise AlignmentInvalidated('Floor comparison expired')
        simplex=np.vstack([start,start+np.diag([.04,.04,.01])])
        fit=minimize(cost,start,method='Nelder-Mead',options={'initial_simplex':simplex,'maxiter':65})
        pose=(np.asarray(seed)+fit.x).tolist()
        pose[2]=math.remainder(pose[2],math.tau)
        if not nearby(pose,seed,.10,.055) or not nearby(pose,second,.10,.055):
            continue
        evidence=FloorMatch(pose,instance,list(odom),time.monotonic(),reference,pts,far)
        if evidence.supports(current,pose):
            candidates.append((fit.fun,evidence))
    if not candidates:
        raise NeedsSeed('The saved revisions do not agree on surrounding walls')
    evidence=min(candidates,key=lambda row:row[0])[1]
    from dataclasses import replace
    evidence=replace(evidence,local=predict_local((reference,current),front,evidence.pose))
    # Freeze the estimate. None of these scans select/refine among candidates.
    for _ in range(6):
        s,geom,_=read()
        if not evidence.corroborates(current,s,geom,evidence.pose):
            raise NeedsSeed('Fresh scans disagree with the two saved floors')
    print('Both floor revisions agree on surrounding grid and 6 fresh scans',evidence.pose,flush=True)
    return evidence.pose,evidence
