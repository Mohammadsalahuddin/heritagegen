"""Single-photo photogrammetric check of the dome height (Ahsan Manzil 01.jpg, Hasselblad L1D-20c, EXIF f = 10.26 mm).
Known: plan positions (model frame, from OSM outline + measured drawing) and the camera focal length.
Unknown: camera pose, height of the cornice-ledge underside Zl and of the knob top Zk, both measured above the wall base Zb (top of plinth)."""
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
W, H = 5464, 3640
f = 10.26 / (13.2 / 5472)            # 1-inch sensor, native 5472 px wide -> 4254 px
cx, cy = W / 2, H / 2
pts = [  # name, image (u, v), world (x, y, height-key)
    ("WP_SW ledge", (2309.5, 1162.4), (0.0, 0.5, "Zl")),
    ("WP_SE ledge", (2622.0, 1179.2), (8.4, 0.5, "Zl")),
    ("EP_SW ledge", (4061.0, 1271.5), (45.8, 0.5, "Zl")),
    ("EP_SE ledge", (4368.5, 1294.2), (54.2, 0.5, "Zl")),
    ("EP_SW base",  (3999.5, 1649.0), (45.8, 0.5, "Zb")),
    ("EP_SE base",  (4297.5, 1667.0), (54.2, 0.5, "Zb")),
    ("knob top",    (3376.0, 561.5),  (27.1, 11.2, "Zk")),
]
def project(p, X):
    R = Rot.from_rotvec(p[:3]).as_matrix(); t = p[3:6]
    Xc = (R @ X.T).T + t
    return np.c_[f * Xc[:, 0] / Xc[:, 2] + cx, f * Xc[:, 1] / Xc[:, 2] + cy]
def world(p, Zb):
    Z = {"Zb": Zb, "Zl": p[6], "Zk": p[7]}
    return np.array([[x, y, Z[k]] for _, _, (x, y, k) in pts])
uv = np.array([q[1] for q in pts])
def resid(p, Zb): return (project(p, world(p, Zb)) - uv).ravel()
# initial pose: camera at the GPS position, looking north and down ~30 deg
C0 = np.array([15.1, -102.2, 50.0])
pitch = np.radians(28)
Rwc = np.array([[1, 0, 0], [0, -np.sin(pitch), -np.cos(pitch)], [0, np.cos(pitch), -np.sin(pitch)]])  # world->camera: x right, y down, z forward
Rwc = np.array([[1, 0, 0], [0, -np.sin(pitch), -np.cos(pitch)], [0, np.cos(pitch), -np.sin(pitch)]])
# rows: camera axes expressed in world; forward = (0, cos p, -sin p), down = (0, -sin p, -cos p) ... build properly
fwd = np.array([0, np.cos(pitch), -np.sin(pitch)]); right = np.array([1, 0, 0]); down = np.cross(fwd, right)
R0 = np.vstack([right, down, fwd])
p0 = np.r_[Rot.from_matrix(R0).as_rotvec(), -R0 @ C0, 11.5, 26.6]
for Zb in (1.0, 1.22):
    sol = least_squares(resid, p0, args=(Zb,), x_scale=np.r_[np.ones(3) * 0.1, np.ones(3) * 10, 1, 1])
    p = sol.x; R = Rot.from_rotvec(p[:3]).as_matrix(); C = -R.T @ p[3:6]
    r = sol.fun.reshape(-1, 2)
    J = sol.jac; cov = np.linalg.pinv(J.T @ J) * (np.sum(sol.fun ** 2) / max(1, len(sol.fun) - len(p)))
    print(f"wall base Zb = {Zb:.2f} m  ->  cornice-ledge underside Zl = {p[6]:.2f} m (+-{np.sqrt(cov[6,6]):.2f}),  knob top Zk = {p[7]:.2f} m (+-{np.sqrt(cov[7,7]):.2f})")
    print(f"   camera at x={C[0]:.1f} y={C[1]:.1f} z={C[2]:.1f} m (EXIF GPS: x=15.1 y=-102.2, alt 57)   rms reprojection = {np.sqrt(np.mean(r**2)):.2f} px")
    for (nm, _, _), e in zip(pts, r): print(f"      {nm:12s} residual {e[0]:6.2f} {e[1]:6.2f}")
    # sensitivity: perturb plan coordinates of the dome axis by +-0.5 m in y and pixel picks by +-3 px
    base = p.copy()
    for dy in (-0.5, 0.5):
        pts_mod = list(pts); nm, u, (x, y, k) = pts_mod[-1]; pts_mod[-1] = (nm, u, (x, y + dy, k))
        globals()["pts"], keep = pts_mod, pts
        s2 = least_squares(resid, base, args=(Zb,)); print(f"      dome axis y {dy:+.1f} m -> Zk = {s2.x[7]:.2f}")
        globals()["pts"] = keep
