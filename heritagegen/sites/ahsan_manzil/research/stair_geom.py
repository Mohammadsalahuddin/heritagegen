import numpy as np
from scipy.optimize import brentq
exec(open("pnp_dome2.py").read().split("# --- use")[0].split("for L in")[0])
P = np.load("pose_am01.npy")
def y_at(v, z, x=27.1):
    f = lambda y: project(P, np.array([[x, y, z]]))[0, 1] - v
    return brentq(f, -60, 40)
def u_at(y, z, x=27.1): return project(P, np.array([[x, y, z]]))[0, 0]
print("stair centre column at ground, y=-20: u =", round(u_at(-20, 0), 1), "; at FF y=-5: u =", round(u_at(-5, 6), 1))
for FF in (6.0, 6.6):
    n_up, n_lo, n_ap = 22, 19, 2
    r = FF / (n_up + n_lo + n_ap)
    z_mid = FF - n_up * r; z_ap = n_ap * r
    yt0 = y_at(1447, FF); yt1 = y_at(1567, FF); ym0 = y_at(1827, z_mid); ym1 = y_at(1884, z_mid)
    yb0 = y_at(2139, z_ap); yf = y_at(2261, 0.0)
    print(f"FF={FF}: riser {r:.3f} m; top landing y {yt0:.2f} -> {yt1:.2f} (depth {yt0-yt1:.2f}); upper flight run {yt1-ym0:.2f} m ({(yt1-ym0)/(n_up-1):.3f}/tread); "
          f"mid landing {ym0:.2f} -> {ym1:.2f} (depth {ym0-ym1:.2f}) at z={z_mid:.2f}; lower flight run {ym1-yb0:.2f} ({(ym1-yb0)/(n_lo-1):.3f}/tread); foot (ground) y = {yf:.2f}")
FF = 6.6; r = FF / 43
for nm, v, z in [("bottom landing back", 2139, 2 * r), ("bottom landing front", 2164, 2 * r), ("apron back", 2187, r), ("apron front", 2240, r), ("ground at foot", 2261, 0)]:
    print(f"{nm:22s} y = {y_at(v, z):7.2f}")
import json
lines = {}
for nm, x, y in [("body_x15", 15.0, 1.5), ("body_x40", 40.0, 1.5), ("pav_x2", 2.0, 0.5), ("pav_x52", 52.0, 0.5)]:
    lines[nm] = [[round(float(z), 2)] + [round(float(c), 1) for c in project(P, np.array([[x, y, z]]))[0]] for z in np.arange(10, 17.01, 0.5)]
json.dump(lines, open("parapet_lines.json", "w")); print({k: (v[0], v[-1]) for k, v in lines.items()})
