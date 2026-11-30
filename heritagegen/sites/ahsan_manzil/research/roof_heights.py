import numpy as np
from scipy.optimize import brentq
exec(open("pnp_dome2.py").read().split("# --- use")[0].split("for L in")[0])
P = np.load("pose_am01.npy")
def z_at(v, x, y):
    return brentq(lambda z: project(P, np.array([[x, y, z]]))[0, 1] - v, -5, 40)
for nm, v, x, y in [("body parapet top (x15)", 1103, 15, 1.5), ("body parapet top (x40)", 1165, 40, 1.5), ("pavilion parapet top (x2)", 1068, 2, 0.5),
                    ("pavilion parapet top (x52)", 1196, 52, 0.5), ("body cornice ledge top (x15)", 1153, 15, 1.3), ("raised box front top edge (x40, y=5)", 1088, 40, 5.0),
                    ("raised box front top edge (x40, y=4)", 1088, 40, 4.0), ("raised box top far edge? (x15, y=15)", 1024, 15, 15.0), ("box front edge (x15,y=5)", 1027, 15, 5.0)]:
    print(f"{nm:40s} z = {z_at(v, x, y):6.2f}")
