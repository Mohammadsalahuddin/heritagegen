"""heritagegen.exporters: one scene, four targets.

write_mjcf    MuJoCo MJCF (collision-only geoms in group 3, invisible; a free test body for checks)
write_sdf     Gazebo / ROS 2 SDF 1.8, one static link
write_webots  Webots R2025a world (ENU; base nodes only, so no EXTERNPROTO lines are needed): one Solid per element group, visual shapes + boundingObject
write_maps    Nav2 occupancy maps (PGM + YAML): one per floor and one at ground level for the site
write_rooms   JSON with levels, rooms / named places (navigation goals) and provenance

All writers read the same element list, so a change in the site script reaches every simulator at once.
The spec dict carries everything that is site-specific (names, extents, levels, provenance).
"""
import math, json, collections
import numpy as np

from .core import B, ROOMS


def _eul_mj(b):
    r, p, y = b["roll"], b.get("pitch", 0.0), b["yaw"]
    return f' euler="{r:.5f} {p:.5f} {y:.5f}"' if (r or p or y) else ""


def _geom_mj(b):
    r = b["rgba"]; cc = ' contype="0" conaffinity="0"' if b["kind"] == "vis" else ""
    if b["kind"] == "coll" or b.get("novis"): cc, r = ' group="3"', (r[0], r[1], r[2], 0)
    x, y, z = b["c"]
    if b.get("tex"): return f'    <geom name="{b["name"]}" type="mesh" mesh="{b["mesh"]}" pos="0 0 0"{cc} material="m_{b["tex"]}"/>'
    if b["shape"] == "box": sz = f'type="box" size="{b["s"][0] / 2:.3f} {b["s"][1] / 2:.3f} {b["s"][2] / 2:.3f}"'
    elif b["shape"] in ("cyl", "cyl8"): sz = f'type="cylinder" size="{b["s"][0]:.3f} {b["s"][1] / 2:.3f}"'
    elif b["shape"] == "sph": sz = f'type="sphere" size="{b["s"][0]:.3f}"'
    else: sz = f'type="mesh" mesh="{b["mesh"]}"'
    return f'    <geom name="{b["name"]}" {sz} pos="{x:.3f} {y:.3f} {z:.3f}"{_eul_mj(b)}{cc} rgba="{r[0]} {r[1]} {r[2]} {r[3]}"/>'


def write_mjcf(spec, texinfo):
    open(f'{spec["name"]}_{spec["tag"]}{spec["suffix"]}.xml', "w").write(
        f'<mujoco model="{spec["name"]}_{spec["tag"]}">\n  <compiler angle="radian"/>\n  <option timestep="0.002"/>\n'
        f'  <statistic center="{spec["mj_center"]}" extent="{spec["mj_extent"]}"/>\n'
        '  <visual><headlight ambient="0.32 0.32 0.32" diffuse="0.5 0.5 0.5"/><global offwidth="1600" offheight="1000"/><quality shadowsize="4096"/></visual>\n'
        f'  <asset><texture type="skybox" builtin="gradient" rgb1="0.62 0.75 0.92" rgb2="0.95 0.96 0.98" width="256" height="256"/>\n'
        + "".join(f'    <mesh name="{b["mesh"]}" file="{b["s"][0]}" inertia="shell"/>\n' for b in B if b["shape"] == "mesh" and not b.get("novis"))
        + "".join(f'    <texture name="t_{t}" type="2d" file="{texinfo[t]["file"]}"/>\n    <material name="m_{t}" texture="t_{t}" specular="{0.5 - 0.4 * texinfo[t]["roughness"]:.2f}" shininess="{0.6 - 0.5 * texinfo[t]["roughness"]:.2f}"/>\n'
                  for t in sorted({b["tex"] for b in B if b.get("tex")})) + '  </asset>\n'
        f'  <worldbody>\n    <light pos="{spec["mj_light"]}" dir="-0.3 0.6 -1" directional="true" castshadow="true" diffuse="0.55 0.55 0.55"/>\n'
        + "\n".join(_geom_mj(b) for b in B if not (b.get("novis") and b["kind"] == "vis")) +
        f'\n    <body name="test_robot" pos="{spec["test_body"]}"><freejoint/><geom type="box" size="0.25 0.2 0.1" mass="10" rgba="0.1 0.3 0.8 1"/></body>\n  </worldbody>\n</mujoco>\n')


def write_sdf(spec, texinfo):
    def geom_sdf(b):
        r = b["rgba"]; x, y, z = b["c"]
        if b["shape"] == "box": geo = f'<geometry><box><size>{b["s"][0]:.3f} {b["s"][1]:.3f} {b["s"][2]:.3f}</size></box></geometry>'
        elif b["shape"] == "sph": geo = f'<geometry><sphere><radius>{b["s"][0]:.3f}</radius></sphere></geometry>'
        elif b["shape"] == "mesh": geo = f'<geometry><mesh><uri>{b["s"][0]}</uri></mesh></geometry>'
        else: geo = f'<geometry><cylinder><radius>{b["s"][0]:.3f}</radius><length>{b["s"][1]:.3f}</length></cylinder></geometry>'
        pose = f'<pose>{x:.3f} {y:.3f} {z:.3f} {b["roll"]:.5f} {b.get("pitch", 0.0):.5f} {b["yaw"]:.5f}</pose>'
        col = "" if b["kind"] == "vis" else f'      <collision name="{b["name"]}_c">{pose}{geo}</collision>\n'
        cs = f'{r[0]} {r[1]} {r[2]} {r[3]}'
        if b["kind"] == "coll" or b.get("novis"): return col.rstrip("\n")
        if b.get("tex"):
            t = texinfo[b["tex"]]
            return col + (f'      <visual name="{b["name"]}_v">{pose}{geo}<material><ambient>0.8 0.8 0.8 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.05 0.05 0.05 1</specular><pbr><metal><albedo_map>{t["file"]}</albedo_map>'
                          f'<roughness>{t["roughness"]}</roughness><metalness>0</metalness></metal></pbr></material></visual>')
        return col + f'      <visual name="{b["name"]}_v">{pose}{geo}<material><ambient>{cs}</ambient><diffuse>{cs}</diffuse></material></visual>'
    open(f'{spec["name"]}_{spec["tag"]}{spec["suffix"]}.sdf', "w").write(
        f'<?xml version="1.0"?>\n<sdf version="1.8">\n  <model name="{spec["name"]}_{spec["tag"]}">\n    <static>true</static>\n    <link name="structure">\n'
        + "\n".join(geom_sdf(b) for b in B if not (b.get("novis") and b["kind"] == "vis")) + '\n    </link>\n  </model>\n</sdf>\n')


def _obj_faces(path):
    try:
        with open(path) as f: return sum(1 for l in f if l.startswith("f "))
    except OSError: return 0


def _look_orientation(pos, target):
    """Webots (ENU) Viewpoint orientation (axis-angle) that looks from pos at target; the camera looks along +x, z up"""
    p = np.array([float(v) for v in str(pos).split()]); t = np.array([float(v) for v in str(target).split()])
    d = (t - p) / np.linalg.norm(t - p); yaw = math.atan2(d[1], d[0]); pitch = -math.asin(d[2])
    cy, sy, cp, sp = math.cos(yaw), math.sin(yaw), math.cos(pitch), math.sin(pitch)
    R = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    ang = math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2)))
    if ang < 1e-9: return "0 0 1 0"
    ax = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2 * math.sin(ang))
    return f"{ax[0]:.4f} {ax[1]:.4f} {ax[2]:.4f} {ang:.4f}"


def write_webots(spec, texinfo):
    def wgeo(b):
        if b["shape"] == "box": return f'Box {{ size {b["s"][0]:.3f} {b["s"][1]:.3f} {b["s"][2]:.3f} }}'
        if b["shape"] == "cyl8": return f'Cylinder {{ radius {b["s"][0]:.3f} height {b["s"][1]:.3f} subdivision 8 }}'
        if b["shape"] == "sph": return f'Sphere {{ radius {b["s"][0]:.3f} subdivision 2 }}'
        if b["shape"] == "mesh": return f'Mesh {{ url "{b["s"][0]}" }}'
        return f'Cylinder {{ radius {b["s"][0]:.3f} height {b["s"][1]:.3f} }}'
    def wrot(b):
        if b["roll"]: return f' rotation 1 0 0 {b["roll"]:.5f}'
        if b.get("pitch"): return f' rotation 0 1 0 {b["pitch"]:.5f}'
        if b["yaw"]: return f' rotation 0 0 1 {b["yaw"]:.5f}'
        return ""
    def wb(b, shape=True):
        r = b["rgba"]; x, y, z = b["c"]
        if shape and b.get("tex"):
            t = texinfo[b["tex"]]
            app = f'PBRAppearance {{ baseColorMap ImageTexture {{ url [ "{t["file"]}" ] }} roughness {t["roughness"]} metalness 0 }}'
        else: app = f'PBRAppearance {{ baseColor {r[0]} {r[1]} {r[2]} roughness 0.8 metalness 0 }}'
        shadow = " castShadows FALSE" if b["shape"] == "mesh" and _obj_faces(b["s"][0]) > 21845 else ""   # Webots casts shadows only below 21845 triangles
        inner = f'Shape {{ appearance {app} geometry {wgeo(b)}{shadow} }}' if shape else wgeo(b)
        rot = "" if b["shape"] in ("cyl", "cyl8", "sph", "mesh") else wrot(b)
        return f'      Pose {{ translation {x:.3f} {y:.3f} {z:.3f}{rot} children [ {inner} ] }}'
    groups = collections.OrderedDict()
    for b in B: groups.setdefault(b["grp"], []).append(b)
    if spec.get("wb_lookat"): orient = _look_orientation(spec["wb_viewpoint"], spec["wb_lookat"])
    else: orient = "0.22 0.12 -0.97 1.95"
    ver = spec.get("webots_version", "R2025a")                 # header version; the file uses only base nodes
    w = (f'#VRML_SIM {ver} utf8\nWorldInfo {{\n  info [ "{spec["world_info"]}" ]\n  basicTimeStep 16\n  coordinateSystem "ENU"\n}}\n'
         f'Viewpoint {{\n  orientation {orient}\n  position {spec["wb_viewpoint"]}\n}}\nBackground {{ skyColor [ 0.62 0.75 0.92 ] luminosity 1.3 }}\n'
         'DirectionalLight { direction 0.3 0.55 -1 intensity 1.6 ambientIntensity 1 castShadows TRUE }\n')
    for g, bs in groups.items():
        col = [x for x in bs if x["kind"] != "vis"]
        w += f'Solid {{\n  name "{spec["wb_prefix"]}_{g}"\n  children [\n    Group {{ children [\n' + "\n".join(wb(x) for x in bs if x["kind"] != "coll" and not x.get("novis")) + '\n    ] }\n  ]\n'
        if col: w += '  boundingObject Group { children [\n' + "\n".join(wb(x, False) for x in col) + '\n  ] }\n'
        w += '}\n'
    open(f'{spec["name"]}_{spec["tag"]}{spec["suffix"]}.wbt', "w").write(w)


# ---------------- Nav2 occupancy maps ----------------
def _fill(m, X0, Y0, res, x, y, sx, sy, yaw, v):
    """set every cell whose centre lies inside the (yawed) rectangle to v"""
    ca, sa = math.cos(yaw), math.sin(yaw)
    cs = [(x + u * ca - w * sa, y + u * sa + w * ca) for u, w in [(-sx / 2, -sy / 2), (sx / 2, -sy / 2), (sx / 2, sy / 2), (-sx / 2, sy / 2)]]
    xs_, ys_ = [c[0] for c in cs], [c[1] for c in cs]
    i0, i1 = max(0, int((min(ys_) - Y0) / res)), min(m.shape[0], int(math.ceil((max(ys_) - Y0) / res)))
    j0, j1 = max(0, int((min(xs_) - X0) / res)), min(m.shape[1], int(math.ceil((max(xs_) - X0) / res)))
    if i1 <= i0 or j1 <= j0: return
    jj, ii = np.meshgrid(np.arange(j0, j1), np.arange(i0, i1))
    px_, py_ = X0 + (jj + 0.5) * res - x, Y0 + (ii + 0.5) * res - y
    sub = m[i0:i1, j0:j1]
    sub[(np.abs(px_ * ca + py_ * sa) <= sx / 2 + 1e-6) & (np.abs(-px_ * sa + py_ * ca) <= sy / 2 + 1e-6)] = v


def _footprint(b):
    """(x, y, sx, sy, z_bottom, z_top, yaw) of an element; ramps use their plan footprint and end heights"""
    x, y, zc = b["c"]; sx, sy, sz = b["s"][:3] if len(b["s"]) >= 3 else (2 * b["s"][0], 2 * b["s"][0], b["s"][-1])
    if b["shape"] in ("cyl", "cyl8"): sx = sy = 2 * b["s"][0]; sz = b["s"][1]
    if b["kind"] == "ramp":
        fx0, fx1, fy0, fy1 = b["foot"]; return (fx0 + fx1) / 2, (fy0 + fy1) / 2, fx1 - fx0, fy1 - fy0, b["zr"][0], b["zr"][1], 0.0
    return x, y, sx, sy, zc - sz / 2, zc + sz / 2, b["yaw"]


def _save_map(m, tag, name, X0, Y0, res):
    H, Wd = m.shape
    open(f"map_{tag}_{name}.pgm", "wb").write(b"P5\n%d %d\n255\n" % (Wd, H) + m[::-1].tobytes())
    open(f"map_{tag}_{name}.yaml", "w").write(f"image: map_{tag}_{name}.pgm\nmode: trinary\nresolution: {res}\norigin: [{X0}, {Y0}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n")


def write_maps(spec):
    """Floor maps: unknown (205) everywhere, free (254) on floor slabs at that level, occupied (0) where an obstacle
    occupies the robot's height band (0.1-1.2 m above the floor). Stairs: occupied on the floor maps, except the
    outdoor approach steps named by spec["floor_free_steps"]. Site map: occupied by default (water), free on the
    ground and on deck slabs, occupied where something stands 0.1-1.2 m above the ground."""
    tag = spec["tag"]
    X0, X1, Y0, Y1 = spec["floor_extent"]; RES = spec["floor_res"]; GF = spec["floors"][0][1]
    H, Wd = int(round((Y1 - Y0) / RES)), int(round((X1 - X0) / RES))
    maps = {}
    for lv, z in spec["floors"]:
        m = np.full((H, Wd), 205, np.uint8)
        for b in B:
            if b["kind"] == "slab" and b["shape"] == "box" and abs(b["c"][2] + b["s"][2] / 2 - z) < 0.05:
                x, y, _ = b["c"]; _fill(m, X0, Y0, RES, x, y, b["s"][0], b["s"][1], b["yaw"], 254)
        for b in B:
            if b["kind"] not in ("obst", "coll", "step", "ramp") or b["shape"] != "box" or b.get("ground") or b.get("riverbed"): continue
            x, y, sx, sy, zb, zt, yaw = _footprint(b)
            if b["kind"] in ("step", "ramp"):
                if lv == spec["floors"][0][0]:
                    if zt <= GF + 0.05 and spec["floor_free_steps"](b, y): _fill(m, X0, Y0, RES, x, y, sx, sy, yaw, 254)
                    elif zb < GF + 1.5: _fill(m, X0, Y0, RES, x, y, sx, sy, yaw, 0)
                continue
            if zb < z + 1.2 and zt > z + 0.1: _fill(m, X0, Y0, RES, x, y, sx, sy, yaw, 0)
        maps[lv] = m; _save_map(m, tag, lv, X0, Y0, RES)
    if spec.get("site_extent"):
        SX0, SX1, SY0, SY1 = spec["site_extent"]; SITE_RES = spec["site_res"]
        ms = np.zeros((int(round((SY1 - SY0) / SITE_RES)), int(round((SX1 - SX0) / SITE_RES))), np.uint8)
        for b in B:
            if b.get("ground") or (b["grp"] == "SITE" and b["kind"] == "slab" and abs(b["c"][2] + b["s"][2] / 2) < 0.05):
                x, y, sx, sy, zb, zt, yaw = _footprint(b); _fill(ms, SX0, SY0, SITE_RES, x, y, sx, sy, yaw, 254)
        for b in B:
            if b.get("ground") or b.get("riverbed") or b["kind"] == "vis" or b["shape"] == "mesh": continue
            x, y, sx, sy, zb, zt, yaw = _footprint(b)
            if b["kind"] == "slab" and zt <= 0.2: continue
            if zb < 1.2 and zt > 0.1: _fill(ms, SX0, SY0, SITE_RES, x, y, sx, sy, yaw, 0)
        maps["SITE"] = ms; _save_map(ms, tag, "SITE", SX0, SY0, SITE_RES)
    return maps


def write_rooms(spec):
    json.dump(dict(model=spec["model_label"], frame=spec["frame"], levels=spec["levels"], stairs=spec["stairs"], rooms=ROOMS,
                   provenance=spec["provenance"]), open(f'rooms_{spec["tag"]}.json', "w"), indent=1)


def write_all(spec, texinfo):
    write_mjcf(spec, texinfo); write_sdf(spec, texinfo); write_webots(spec, texinfo)
    maps = write_maps(spec); write_rooms(spec)
    return maps
