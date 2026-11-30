import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
W, H = 5464, 3640
f0 = 10.26 / (13.2 / 5472); cx, cy = W / 2, H / 2
pts = [("WP_SW ledge", (2309.5, 1162.4), ("x0", 0.5, "Zl")), ("WP_SE ledge", (2622.0, 1179.2), ("x1", 0.5, "Zl")),
       ("EP_SW ledge", (4061.0, 1271.5), ("x2", 0.5, "Zl")), ("EP_SE ledge", (4368.5, 1294.2), ("x3", 0.5, "Zl")),
       ("EP_SW base", (3999.5, 1649.0), ("x2", 0.5, "Zb")), ("EP_SE base", (4297.5, 1667.0), ("x3", 0.5, "Zb")),
       ("knob top", (3376.0, 561.5), ("xm", 11.2, "Zk"))]
uv = np.array([q[1] for q in pts])
def unpack(p, L):
    w = p[8]; xs = {"x0": 0.0, "x1": w, "x2": L - w, "x3": L, "xm": L / 2}
    return xs
def project(p, X):
    R = Rot.from_rotvec(p[:3]).as_matrix(); Xc = (R @ X.T).T + p[3:6]
    x, y = Xc[:, 0] / Xc[:, 2], Xc[:, 1] / Xc[:, 2]; r2 = x * x + y * y; d = 1 + p[9] * r2
    return np.c_[f0 * x * d + cx, f0 * y * d + cy]
def world(p, Zb, L):
    xs = unpack(p, L); Z = {"Zb": Zb, "Zl": p[6], "Zk": p[7]}
    return np.array([[xs[a], b, Z[k]] for _, _, (a, b, k) in pts])
def resid(p, Zb, L): return (project(p, world(p, Zb, L)) - uv).ravel()
fwd = np.array([0, np.cos(np.radians(28)), -np.sin(np.radians(28))]); right = np.array([1, 0, 0]); down = np.cross(fwd, right)
R0 = np.vstack([right, down, fwd]); C0 = np.array([15.0, -105.0, 40.0])
for L in (54.2,):
    for Zb in (1.0, 1.22):
        p0 = np.r_[Rot.from_matrix(R0).as_rotvec(), -R0 @ C0, 11.5, 27.0, 8.4, 0.0]
        s = least_squares(resid, p0, args=(Zb, L), x_scale=np.r_[np.ones(3) * .1, np.ones(3) * 10, 1, 1, 1, .01])
        p = s.x; R = Rot.from_rotvec(p[:3]).as_matrix(); C = -R.T @ p[3:6]; r = s.fun.reshape(-1, 2)
        J = s.jac; cov = np.linalg.pinv(J.T @ J) * (np.sum(s.fun ** 2) / max(1, len(s.fun) - len(p)))
        print(f"L={L} Zb={Zb}: ledge Zl={p[6]:.2f}+-{np.sqrt(cov[6,6]):.2f}  knob top Zk={p[7]:.2f}+-{np.sqrt(cov[7,7]):.2f}  pavilion width={p[8]:.2f}+-{np.sqrt(cov[8,8]):.2f}  k1={p[9]:.3f}  cam=({C[0]:.1f},{C[1]:.1f},{C[2]:.1f})  rms={np.sqrt(np.mean(r**2)):.2f}px")
        print("   residuals:", " ".join(f"{a:.1f},{b:.1f}" for a, b in r))

# --- use the Zb = 1.10 m solution to predict image positions along vertical lines in front of the drum
import json
Zb = 1.10
p0 = np.r_[Rot.from_matrix(R0).as_rotvec(), -R0 @ C0, 11.5, 27.0, 8.4, 0.0]
s = least_squares(resid, p0, args=(Zb, 54.2)); P = s.x
np.save("pose_am01.npy", P)
print("Zb=1.10 -> Zl=%.2f Zk=%.2f" % (P[6], P[7]))
out = {}
for nm, y in [("drum_face", 11.2 - 3.51), ("entab_front", 11.2 - 4.5), ("axis", 11.2)]:
    zs = np.arange(10.0, 28.01, 0.25)
    X = np.c_[np.full_like(zs, 27.1), np.full_like(zs, y), zs]
    out[nm] = [[round(float(z), 2), round(float(u), 1), round(float(v), 1)] for z, (u, v) in zip(zs, project(P, X))]
json.dump(out, open("drum_lines.json", "w"))
print(out["drum_face"][::8])
