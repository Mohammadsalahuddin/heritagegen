"""heritagegen.validate: executable acceptance checks on the exported MuJoCo model and the Nav2 maps.

The checks are data (a YAML file per site), so they travel with the site and can be rerun after every change:

  rooms     drop a 0.5 x 0.4 x 0.2 m, 10 kg test box onto the centre of every room / named place; it must rest
            0.1 m above the declared floor level without sliding (catches holes, missing or misplaced slabs)
  points    the same drop test at named points (decks, roofs, passages under stairs)
  sinks     points where the box must fall below a level (water)
  flights   the box dropped on a stair or ramp must come to rest on the flight line and stay on the flight
  pushes    a 200 N horizontal push; walls, railings and edges must stop the box (expect_block), openings must not
  map_cells occupancy values expected at named points of a Nav2 map (0 occupied, 254 free)

Level names (keys of the rooms file "levels") may be used wherever a height is expected.
"""
import json
import numpy as np
import yaml


def _drop(mujoco, m, d, x, y, z, steps=700):
    mujoco.mj_resetData(m, d); d.qpos[:3] = [x, y, z + 0.5]
    for _ in range(steps): mujoco.mj_step(m, d)
    return d.qpos[2], np.hypot(d.qpos[0] - x, d.qpos[1] - y)


def _push(mujoco, m, d, x, y, z, dirv, steps=2500, f=200.0):
    mujoco.mj_resetData(m, d); d.qpos[:3] = [x, y, z + 0.15]
    for _ in range(steps):
        d.xfrc_applied[1, :2] = f * np.array(dirv) - 40 * d.qvel[:2]; mujoco.mj_step(m, d)
    return float(np.dot(d.qpos[:2] - [x, y], dirv)), d.qpos[2]


def _read_map(path_yaml):
    y = yaml.safe_load(open(path_yaml)); im = open(path_yaml.replace(".yaml", ".pgm"), "rb").read()
    hdr = im.split(b"\n", 3); Wd, H = map(int, hdr[1].split())
    return y, np.frombuffer(hdr[3], np.uint8).reshape(H, Wd)[::-1]


def run(checks_path, name, tag, variants=("", "_ramp"), out=print):
    """Run every check of checks_path against <name>_<tag><variant>.xml in the current folder. Returns the failure count."""
    import mujoco
    C = yaml.safe_load(open(checks_path)); R = json.load(open(f"rooms_{tag}.json")); LV = R["levels"]
    z_ = lambda v: LV[v] if isinstance(v, str) else float(v)
    fails, total = 0, 0
    def report(ok, text):
        nonlocal fails, total
        fails += not ok; total += 1; out(f"  {text} {'OK' if ok else 'FAIL'}")
    for variant in variants:
        m = mujoco.MjModel.from_xml_path(f"{name}_{tag}{variant}.xml"); d = mujoco.MjData(m)
        out(f"== {variant or '_steps'}: {m.ngeom} geoms")
        ovr = C.get("room_drop_overrides", {})
        for r in R["rooms"]:
            x, y = ovr.get(f'{r["floor"]}/{r["name"]}', r["centre"])
            z, dr = _drop(mujoco, m, d, x, y, r["z"])
            report(abs(z - (r["z"] + 0.1)) < 0.03 and dr < 0.05, f"room {r['floor']:4s} {r['name']:28s} z={z:6.2f}")
        for nm, (x, y, z) in C.get("points", {}).items():
            z = z_(z); zz, dr = _drop(mujoco, m, d, x, y, z)
            report(abs(zz - (z + 0.1)) < 0.03 and dr < 0.05, f"point {nm:33s} z={zz:6.2f}")
        for nm, (x, y, below) in C.get("sinks", {}).items():
            zz, dr = _drop(mujoco, m, d, x, y, 0.0, 1500)
            report(zz < z_(below), f"sink {nm:34s} z={zz:6.2f}")
        for nm, (x, y, ya, za, yb, zb) in C.get("flights", {}).items():
            za, zb = z_(za), z_(zb); z0 = za + (zb - za) * (y - ya) / (yb - ya)
            zz, dr = _drop(mujoco, m, d, x, y, z0 - 0.1, 3000); yf = d.qpos[1]; vel = np.linalg.norm(d.qvel[:3])
            zexp = za + (zb - za) * np.clip((yf - ya) / (yb - ya), 0, 1)
            report(abs(zz - zexp) < 0.4 and dr < 1.2 and vel < 0.05 and min(ya, yb) - 0.3 < yf < max(ya, yb) + 0.3,
                   f"flight {nm:32s} z={zz:6.2f} (flight {zexp:5.2f}) drift={dr:.2f}")
        for nm, (x, y, z, dx, dy, expect_block) in C.get("pushes", {}).items():
            z = z_(z); dist, zf = _push(mujoco, m, d, x, y, z, (dx, dy))
            report(((dist < 2.0) and zf > z - 0.2) if expect_block else (dist > 6.0), f"push {nm:34s} travelled={dist:5.2f} m z={zf:5.2f}")
    for mapname, cells in C.get("map_cells", {}).items():
        y, a = _read_map(f"map_{tag}_{mapname}.yaml")
        for nm, (x, yy, want) in cells.items():
            v = a[int((yy - y["origin"][1]) / y["resolution"]), int((x - y["origin"][0]) / y["resolution"])]
            report(v == want, f"map {mapname} {nm:24s} {v:3d}")
    out(f"CHECKS: {total}  FAILS: {fails}")
    return fails
