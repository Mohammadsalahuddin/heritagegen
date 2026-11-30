import numpy as np
from scipy.optimize import brentq
exec(open("pnp_dome2.py").read().split("# --- use")[0].split("for L in")[0])
P = np.load("pose_am01.npy")
def z_at(v, y):
    f = lambda z: project(P, np.array([[27.1, y, z]]))[0, 1] - v
    return brentq(f, 0, 40)
rows = [("fanlight top (top of door opening)", 905, 7.69), ("door sill (bottom of wooden door)", 1011, 7.69),
        ("shadow under entablature cornice", 824, 6.67), ("top of entablature cornice (lit)", 803, 6.40),
        ("grey drum base / top step", 1012, 7.4), ("lowest step edge seen", 1062, 5.2)]
for nm, v, y in rows:
    print(f"{nm:38s} v={v:5d}  plane y={y:5.2f}  ->  z = {z_at(v, y):5.2f} m")
for nm, v, y in [("knob top", 561.5, 11.2), ("knob neck ring", 574, 10.85), ("collar dark band", 613, 10.6), ("collar lower edge", 626, 10.5),
                 ("dome front surface at v=700", 700, 11.2 - 2.6), ("architrave shadow", 861, 7.2), ("capital band", 895, 7.4)]:
    print(f"{nm:38s} v={v:6.1f}  plane y={y:5.2f}  ->  z = {z_at(v, y):5.2f} m")
