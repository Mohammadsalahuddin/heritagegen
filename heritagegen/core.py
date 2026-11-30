"""heritagegen.core: the scene model.

A scene is one ordered list of elements B. Every element is a primitive (box, cylinder, sphere or mesh) with a
*kind* that says how simulators must treat it:

  obst   solid, visible obstacle (walls, piers)          slab   walkable floor or landing
  step   one stair tread (steps variant)                 ramp   inclined walkable plane (ramp variant)
  coll   collision only, invisible (railings, simplified masses behind ornament)
  vis    visual only, no collision (meshes, ornament)

Visual-only ornament is collected per material in DECOR (trimesh meshes) and exported as one OBJ per material.
Exporters (heritagegen.exporters) translate the same list into MJCF, SDF, Webots and Nav2 maps, so every
simulator sees the same geometry. Site scripts call the functions below; they never write files themselves.
"""
import math, collections
import numpy as np
import trimesh
from shapely.geometry import Polygon, Point, box as sbox
from shapely.ops import unary_union


class Scene:
    """Build options shared by the primitives (set by the CLI before a site script runs)."""
    def __init__(self):
        self.reset()

    def reset(self, stairs="steps", textured=True, riser=1 / 6.2, door=1.8, wall_t=0.78, gallery=None, overrides=None):
        self.stairs, self.textured = stairs, textured
        self.overrides = overrides or {}                          # parameter name -> value (heritagegen build --set NAME=VALUE)            # "steps" | "ramp"; textured meshes or flat colours
        self.riser, self.door, self.wall_t = riser, door, wall_t  # default stair riser, door width, wall thickness (m)
        self.gallery = gallery or {}                              # (floor, room name) -> museum gallery number
        B.clear(); ROOMS.clear(); DECOR.clear(); PALETTE.clear()


B, ROOMS = [], []                               # elements; rooms and named places (navigation goals)
DECOR = collections.defaultdict(list)           # material -> [trimesh.Trimesh] (visual-only ornament)
PALETTE = {}                                    # colour name -> RGBA, filled by the site
S = Scene()

__all__ = ["S", "B", "ROOMS", "DECOR", "PALETTE", "Scene", "sbox", "Polygon", "Point", "unary_union"] + ['add', 'box', 'wall', 'room', 'stairs', 'ring', '_to_world_xz', '_to_world_yz', 'arch_hole', 'panel', 'dbox', 'dcyl', 'dsph', 'half_disc', 'lathe', 'urn', 'bud', 'baluster', 'corinthian', 'radial', 'meridian', 'oct_prism', 'flat', 'obox', 'seg_box', 'stairs_n']

def add(grp, kind, shape, c, s, col, yaw=0.0, roll=0.0, **kw):
    B.append(dict(name=f"{grp}_{kind}_{len(B)}", grp=grp, kind=kind, shape=shape, c=c, s=s, yaw=yaw, roll=roll, rgba=PALETTE[col], col=col, **kw))
def box(grp, kind, x0, x1, y0, y1, z0, z1, col, **kw):
    if x1 - x0 < 1e-4 or y1 - y0 < 1e-4 or z1 - z0 < 1e-4: return
    add(grp, kind, "box", ((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), (x1 - x0, y1 - y0, z1 - z0), col, **kw)
def wall(grp, a, b, fixed, axis, z0, h, doors=(), t=None, col="wall", lintel=3.0):
    t = S.wall_t if t is None else t; DOOR = S.door
    s, segs = a, []
    for d in sorted(doors):
        segs += [(s, d - DOOR / 2, z0, z0 + h), (d - DOOR / 2, d + DOOR / 2, z0 + lintel, z0 + h)]; s = d + DOOR / 2
    segs.append((s, b, z0, z0 + h))
    for (p, q, za, zb) in segs:
        if axis == "x": box(grp, "obst", p, q, fixed - t / 2, fixed + t / 2, za, zb, col)
        else:           box(grp, "obst", fixed - t / 2, fixed + t / 2, p, q, za, zb, col)
def room(floor, name, x0, x1, y0, y1, z):
    ROOMS.append(dict(floor=floor, name=name, x=[round(x0, 2), round(x1, 2)], y=[round(y0, 2), round(y1, 2)], z=z,
                      centre=[round((x0 + x1) / 2, 2), round((y0 + y1) / 2, 2)]))
    if (floor, name) in S.gallery: ROOMS[-1]["gallery"] = S.gallery[(floor, name)]
def stairs(grp, x0, x1, y0, y1, z0, z1, rise_dir):
    run = (x1 - x0) if rise_dir[1] == "x" else (y1 - y0)
    if S.stairs == "ramp":
        ang = math.atan2(z1 - z0, run); ln = math.hypot(z1 - z0, run); th = 0.3
        cxm, cym, czm = (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2 - th / 2 * math.cos(ang)
        sgn = 1 if rise_dir[0] == "+" else -1
        if rise_dir[1] == "y":
            add(grp, "ramp", "box", (cxm, cym + sgn * th / 2 * math.sin(ang), czm), (x1 - x0, ln, th), "stair", roll=sgn * ang)
        else:
            add(grp, "ramp", "box", (cxm + sgn * th / 2 * math.sin(ang), cym, czm), (ln, y1 - y0, th), "stair", pitch=-sgn * ang)
        B[-1]["foot"] = (x0, x1, y0, y1); B[-1]["zr"] = (z0, z1)
        return
    n = max(1, round((z1 - z0) / S.riser)); tread = run / n
    for i in range(n):
        top = z0 + (z1 - z0) * (i + 1) / n; bot = max(0.0, z0 - 0.05)
        if rise_dir == "+y": box(grp, "step", x0, x1, y0 + i * tread, y0 + (i + 1) * tread, bot, top, "stair")
        if rise_dir == "-y": box(grp, "step", x0, x1, y1 - (i + 1) * tread, y1 - i * tread, bot, top, "stair")
        if rise_dir == "+x": box(grp, "step", x0 + i * tread, x0 + (i + 1) * tread, y0, y1, bot, top, "stair")
        if rise_dir == "-x": box(grp, "step", x1 - (i + 1) * tread, x1 - i * tread, y0, y1, bot, top, "stair")
def ring(grp, cx, cy, r_in, t, z0, z1, n=16, doors_deg=(), lintel=3.0, col="wall", kind="obst"):
    rc = r_in + t / 2
    for i in range(n):
        a = 2 * math.pi * i / n; deg = math.degrees(a) % 360
        is_door = any(min(abs(deg - d), 360 - abs(deg - d)) < 1 for d in doors_deg)
        za = z0 + lintel if is_door else z0
        add(grp, kind, "box", (cx + rc * math.cos(a), cy + rc * math.sin(a), (za + z1) / 2),
            (2 * math.pi * rc / n + 0.3, t, z1 - za), col, yaw=a + math.pi / 2)
def _to_world_xz(m, y_face, inward):
    """mesh built in (u, v, t) = (x, z, depth) -> world (x, y_face + sign*t, z)"""
    sgn = 1.0 if inward else -1.0
    T = np.array([[1, 0, 0, 0], [0, 0, sgn, y_face], [0, 1, 0, 0], [0, 0, 0, 1]], float)
    m.apply_transform(T)
    if np.linalg.det(T[:3, :3]) < 0: m.invert()
    return m
def _to_world_yz(m, x_face, inward):
    """mesh built in (u, v, t) = (y, z, depth) -> world (x_face + sign*t, y, z)"""
    sgn = 1.0 if inward else -1.0
    T = np.array([[0, 0, sgn, x_face], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)
    m.apply_transform(T)
    if np.linalg.det(T[:3, :3]) < 0: m.invert()
    return m
def arch_hole(c, w, z_sill, z_spring):
    return unary_union([sbox(c - w / 2, z_sill, c + w / 2, z_spring), Point(c, z_spring).buffer(w / 2, 24)])
def panel(mat, u0, u1, v0, v1, holes, face, plane="xz", inward=True, t=0.6):
    poly = sbox(u0, v0, u1, v1)
    if holes: poly = poly.difference(unary_union(holes))
    if poly.is_empty: return
    m = trimesh.creation.extrude_polygon(poly, t)
    DECOR[mat].append(_to_world_xz(m, face, inward) if plane == "xz" else _to_world_yz(m, face, inward))
def dbox(mat, x0, x1, y0, y1, z0, z1):
    if x1 - x0 < 1e-4 or y1 - y0 < 1e-4 or z1 - z0 < 1e-4: return
    m = trimesh.creation.box(extents=(x1 - x0, y1 - y0, z1 - z0))
    m.apply_translation(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)); DECOR[mat].append(m)
def dcyl(mat, x, y, z0, z1, r, sections=12):
    m = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=sections); m.apply_translation((x, y, (z0 + z1) / 2)); DECOR[mat].append(m)
def dsph(mat, x, y, z, r):
    m = trimesh.creation.icosphere(subdivisions=2, radius=r); m.apply_translation((x, y, z)); DECOR[mat].append(m)
def half_disc(mat, c, z_spring, r, face, inward, t=0.06, plane="xz"):
    poly = Point(c, z_spring).buffer(r, 24).intersection(sbox(c - r, z_spring, c + r, z_spring + r))
    m = trimesh.creation.extrude_polygon(poly, t)
    DECOR[mat].append(_to_world_xz(m, face, inward) if plane == "xz" else _to_world_yz(m, face, inward))
def lathe(mat, x, y, z0, prof, sections=16):
    """surface of revolution; prof = [(dz, r), ...] bottom to top"""
    pts = np.array([[r, dz] for dz, r in prof], float)
    pts = np.vstack([[0.0, pts[0, 1]], pts, [0.0, pts[-1, 1]]])
    m = trimesh.creation.revolve(pts, sections=sections); m.apply_translation((x, y, z0)); DECOR[mat].append(m)
def urn(mat, x, y, z0, h):
    s = h
    lathe(mat, x, y, z0, [(0, .16 * s), (.10 * s, .16 * s), (.14 * s, .08 * s), (.25 * s, .10 * s), (.45 * s, .21 * s), (.62 * s, .20 * s),
                          (.72 * s, .12 * s), (.78 * s, .15 * s), (.84 * s, .07 * s), (.93 * s, .06 * s), (1.0 * s, .01 * s)], 12)
def bud(mat, x, y, z0, h, r):
    """onion-bud finial (photos): neck, swelling bulb, pointed tip"""
    lathe(mat, x, y, z0, [(0, .55 * r), (.08 * h, .55 * r), (.12 * h, .4 * r), (.3 * h, .85 * r), (.45 * h, r), (.6 * h, .9 * r),
                          (.75 * h, .55 * r), (.88 * h, .22 * r), (1.0 * h, .02 * r)], 14)
def baluster(mat, x, y, z0, h):
    s = h
    lathe(mat, x, y, z0, [(0, .07 * s), (.08 * s, .07 * s), (.12 * s, .05 * s), (.35 * s, .085 * s), (.50 * s, .07 * s), (.70 * s, .04 * s),
                          (.85 * s, .035 * s), (.90 * s, .06 * s), (1.0 * s, .06 * s)], 10)
def corinthian(mat, x, y, z0, h, r):
    """column: moulded base, slightly tapered shaft, bell capital with abacus"""
    lathe(mat, x, y, z0, [(0, 1.45 * r), (.05 * h, 1.45 * r), (.06 * h, 1.25 * r), (.09 * h, 1.2 * r), (.10 * h, 1.0 * r), (.82 * h, .88 * r),
                          (.84 * h, .95 * r), (.85 * h, .88 * r), (.95 * h, 1.25 * r), (.96 * h, 1.5 * r), (1.0 * h, 1.5 * r)], 12)
    m = trimesh.creation.box(extents=(3.0 * r, 3.0 * r, .05 * h)); m.apply_translation((x, y, z0 + .975 * h)); DECOR[mat].append(m)
def radial(mat, poly, t, a, r0, cx, cy, w0=None):
    """polygon drawn in (u = tangential, v = z), extruded t metres outward from radius r0 at angle a"""
    c, s = math.cos(a), math.sin(a)
    m = trimesh.creation.extrude_polygon(poly, t)
    T = np.array([[-s, 0, c, cx + r0 * c], [c, 0, s, cy + r0 * s], [0, 1, 0, 0], [0, 0, 0, 1]], float)
    m.apply_transform(T); DECOR[mat].append(m)
def meridian(mat, poly, t, a, cx, cy):
    """polygon drawn in (u = radius, v = z), extruded t metres thick, centred on the meridian plane at angle a"""
    c, s = math.cos(a), math.sin(a)
    m = trimesh.creation.extrude_polygon(poly, t); m.apply_translation((0, 0, -t / 2))
    T = np.array([[c, 0, -s, cx], [s, 0, c, cy], [0, 1, 0, 0], [0, 0, 0, 1]], float)
    m.apply_transform(T)
    if np.linalg.det(T[:3, :3]) < 0: m.invert()
    DECOR[mat].append(m)
def oct_prism(mat, cx, cy, z0, z1, R, rot=math.pi / 8):
    """regular octagonal prism, circumradius R; rot = angle of the first vertex"""
    poly = Polygon([(cx + R * math.cos(rot + k * math.pi / 4), cy + R * math.sin(rot + k * math.pi / 4)) for k in range(8)])
    m = trimesh.creation.extrude_polygon(poly, z1 - z0); m.apply_translation((0, 0, z0)); DECOR[mat].append(m)
def flat(mat, poly, z0, z1):
    """horizontal polygon (shapely, possibly multi) extruded between z0 and z1"""
    geoms = getattr(poly, "geoms", [poly])
    for g in geoms:
        if g.is_empty or g.area < 1e-3: continue
        m = trimesh.creation.extrude_polygon(g, z1 - z0); m.apply_translation((0, 0, z0)); DECOR[mat].append(m)
def obox(grp, kind, cx, cy, z0, z1, length, width, yaw, col):
    """yawed box (collision and/or visual) centred on (cx, cy)"""
    add(grp, kind, "box", (cx, cy, (z0 + z1) / 2), (length, width, z1 - z0), col, yaw=yaw)
def seg_box(grp, kind, p, q, z0, z1, width, col, trim=0.0):
    (x0, y0), (x1, y1) = p, q
    ln = math.hypot(x1 - x0, y1 - y0) - 2 * trim
    if ln < 0.05: return
    obox(grp, kind, (x0 + x1) / 2, (y0 + y1) / 2, z0, z1, ln, width, math.atan2(y1 - y0, x1 - x0), col)
def stairs_n(grp, x0, x1, ya, yb, za, zb, n, soffit=None, col="stair"):
    """n risers from za (at y=ya, low end) to zb (at y=yb, high end), along y (ya may be > or < yb).
    The last riser lands on the level zb beyond yb; soffit=thickness makes the step a slab instead of solid to the ground."""
    if S.stairs == "ramp":
        lo, hi = sorted([ya, yb]); ang = math.atan2(zb - za, abs(yb - ya)); ln = math.hypot(zb - za, yb - ya); th = 0.3
        sgn = 1 if yb > ya else -1
        add(grp, "ramp", "box", ((x0 + x1) / 2, (ya + yb) / 2 + sgn * th / 2 * math.sin(ang), (za + zb) / 2 - th / 2 * math.cos(ang)),
            (x1 - x0, ln, th), col, roll=sgn * ang); B[-1]["foot"] = (x0, x1, lo, hi); B[-1]["zr"] = (za, zb); return
    t = (yb - ya) / n
    for i in range(n):
        y0_, y1_ = sorted([ya + i * t, ya + (i + 1) * t]); top = za + (zb - za) * (i + 1) / n
        bot = max(0.0, top - soffit) if soffit else max(0.0, za - 0.05)
        box(grp, "step", x0, x1, y0_, y1_, bot, top, col)
