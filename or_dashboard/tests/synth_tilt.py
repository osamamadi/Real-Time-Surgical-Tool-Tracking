"""Synthetic depth scenes for the tilt planner: a bar (axis_deg, one end raised by rise_mm) on the calibrated table, noise, glare holes."""
import numpy as np, math, cv2
from or_dashboard.tests.test_pick import T, INTR, TABLE_Z
def scene(axis_deg, rise_mm, noise=0.0, hole=0.0, seed=1, cx=-250., cy=150., T=T, INTR=INTR, TABLE_Z=TABLE_Z):
    rng=np.random.default_rng(seed); H,W=480,640
    uu,vv=np.meshgrid(np.arange(W),np.arange(H))
    rays=np.stack([(uu-INTR['ppx'])/INTR['fx'],(vv-INTR['ppy'])/INTR['fy'],np.ones_like(uu,float)],-1)
    d=rays@T[:3,:3].T; depth=((TABLE_Z-T[2,3])/d[...,2]).copy()
    mask=np.zeros((H,W),bool); a=math.radians(axis_deg)
    for sl in np.linspace(-65,65,520):
        for t in np.linspace(-5,5,24):
            p=np.array([cx+sl*math.cos(a)-t*math.sin(a), cy+sl*math.sin(a)+t*math.cos(a), TABLE_Z+2+rise_mm*(sl/130+.5)])
            q=T[:3,:3].T@(p-T[:3,3]); u=int(round(q[0]/q[2]*INTR['fx']+INTR['ppx'])); v=int(round(q[1]/q[2]*INTR['fy']+INTR['ppy']))
            if mask[v,u]: depth[v,u]=min(depth[v,u],q[2])
            else: depth[v,u]=q[2]
            mask[v,u]=True
    depth=depth+rng.normal(0,noise,depth.shape)
    if hole: depth[mask & (rng.random(mask.shape)<hole)]=0
    return mask,depth.astype(np.float32)
