"""Gazebo load test for a heritagegen build (Gazebo Harmonic / Garden with `gz`, or Fortress with `ign`).

It writes <build>/gazebo_loadtest/<name>_<tag><variant>_loadtest.sdf: a world with the exported static model
(mesh and texture paths made absolute, so Gazebo finds them from anywhere) plus one 0.5 x 0.4 x 0.2 m, 10 kg
test box for every room, named place and stair flight in the site's checks.yaml. It then runs the Gazebo server
headless, waits for 8 s of simulated time, reads where every box came to rest from the world's pose topic and
applies the same rules as `heritagegen check`. Results go to <build>/gazebo_loadtest/results.txt, and the
Gazebo server output to <build>/gazebo_loadtest/gazebo_server.log.

  python3 tools/gazebo_loadtest.py ahsan_manzil build/ahsan                    # steps variant
  python3 tools/gazebo_loadtest.py ahsan_manzil build/ahsan --variant _ramp
  python3 tools/gazebo_loadtest.py ahsan_manzil build/ahsan --world-only       # only write the world (to open in the GUI)

To look at the world in the GUI:   gz sim build/ahsan/gazebo_loadtest/ahsan_manzil_v6_loadtest.sdf
(with ROS 2 and ros_gz installed:  ros2 launch ros_gz_sim gz_sim.launch.py gz_args:=<that .sdf path>)
"""
import argparse, json, math, os, re, shutil, subprocess, sys, time
import xml.etree.ElementTree as ET
import yaml
from heritagegen.cli import site_dir

SIM_TIME = 8.0
WORLD = "heritagegen_loadtest"


def find_tool():
    """('gz', ['gz', 'sim']) for Garden/Harmonic/Ionic, ('ign', ['ign', 'gazebo']) for Fortress"""
    if shutil.which("gz"):
        try:
            out = subprocess.run(["gz", "sim", "--versions"], capture_output=True, text=True, timeout=30).stdout.strip()
            if out: return "gz", ["gz", "sim"], out.split()[0]
        except Exception: pass
    if shutil.which("ign"):
        out = subprocess.run(["ign", "gazebo", "--versions"], capture_output=True, text=True, timeout=30).stdout.strip()
        return "ign", ["ign", "gazebo"], out.split()[0] if out else "?"
    sys.exit("Neither `gz sim` nor `ign gazebo` was found. Install Gazebo Harmonic (or Fortress) first, or use --world-only.")


def plugins(ns):
    pre = "gz-sim" if ns == "gz" else "ignition-gazebo"; cls = "gz::sim::systems" if ns == "gz" else "ignition::gazebo::systems"
    return "\n".join(f'    <plugin filename="{pre}-{f}-system" name="{cls}::{c}"/>' for f, c in
                     [("physics", "Physics"), ("user-commands", "UserCommands"), ("scene-broadcaster", "SceneBroadcaster")])


def box_model(i, x, y, z):
    m, sx, sy, sz = 10.0, 0.5, 0.4, 0.2
    ixx, iyy, izz = m * (sy * sy + sz * sz) / 12, m * (sx * sx + sz * sz) / 12, m * (sx * sx + sy * sy) / 12
    g = f"<geometry><box><size>{sx} {sy} {sz}</size></box></geometry>"
    return (f'    <model name="T{i}"><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 0</pose><link name="box">'
            f'<inertial><mass>{m}</mass><inertia><ixx>{ixx:.5f}</ixx><iyy>{iyy:.5f}</iyy><izz>{izz:.5f}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>'
            f'<collision name="c">{g}</collision><visual name="v">{g}<material><diffuse>0.1 0.3 0.8 1</diffuse><ambient>0.1 0.3 0.8 1</ambient></material></visual>'
            f'</link></model>')


def build_tests(site, build):
    d = site_dir(site); meta = yaml.safe_load(open(os.path.join(d, "site.yaml"))); C = yaml.safe_load(open(os.path.join(d, "checks.yaml")))
    R = json.load(open(os.path.join(build, f'rooms_{meta["tag"]}.json'))); LV = R["levels"]
    z_ = lambda v: LV[v] if isinstance(v, str) else float(v)
    tests, ovr = [], C.get("room_drop_overrides", {})
    for r in R["rooms"]:
        x, y = ovr.get(f'{r["floor"]}/{r["name"]}', r["centre"]); tests.append(dict(kind="room", name=f'{r["floor"]} {r["name"]}', x=x, y=y, z=r["z"], zt=r["z"] + 0.1, flight=None))
    for nm, (x, y, z) in C.get("points", {}).items(): tests.append(dict(kind="point", name=nm, x=x, y=y, z=z_(z), zt=z_(z) + 0.1, flight=None))
    for nm, (x, y, ya, za, yb, zb) in C.get("flights", {}).items():
        za, zb = z_(za), z_(zb); z0 = za + (zb - za) * (y - ya) / (yb - ya)
        tests.append(dict(kind="flight", name=nm, x=x, y=y, z=z0 - 0.1, zt=None, flight=[ya, za, yb, zb]))
    return meta, tests


def write_world(build, meta, tests, variant, ns):
    src = os.path.join(build, f'{meta["name"]}_{meta["tag"]}{variant}.sdf')
    root = ET.parse(src).getroot(); model = root.find("model")
    absdir = os.path.abspath(build)
    for e in model.iter():
        if e.tag in ("uri", "albedo_map") and e.text and not re.match(r"^\w+://", e.text):
            e.text = "file://" + os.path.join(absdir, e.text).replace(os.sep, "/")
    model_xml = ET.tostring(model, encoding="unicode")
    world = (f'<?xml version="1.0"?>\n<sdf version="1.8">\n  <world name="{WORLD}">\n'
             f'    <physics name="1ms" type="ignored"><max_step_size>0.001</max_step_size><real_time_factor>1.0</real_time_factor></physics>\n'
             f'{plugins(ns)}\n'
             '    <light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 80 0 0 0</pose>'
             '<diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>0.3 0.55 -1</direction></light>\n'
             '    <scene><ambient>0.5 0.5 0.5 1</ambient><background>0.62 0.75 0.92 1</background></scene>\n'
             f'    {model_xml}\n'
             + "\n".join(box_model(i, t["x"], t["y"], t["z"] + 0.5) for i, t in enumerate(tests)) +
             '\n  </world>\n</sdf>\n')
    out = os.path.join(build, "gazebo_loadtest"); os.makedirs(out, exist_ok=True)
    path = os.path.join(out, f'{meta["name"]}_{meta["tag"]}{variant}_loadtest.sdf'); open(path, "w").write(world)
    return path, out


def topic(ns, t, timeout=20):
    r = subprocess.run([ns, "topic", "-e", "-n", "1", "-t", t], capture_output=True, text=True, timeout=timeout)
    return r.stdout


def sim_time(ns):
    s = topic(ns, f"/world/{WORLD}/stats")
    m = re.search(r"sim_time\s*\{([^}]*)\}", s)
    if not m: return None
    # protobuf text omits zero fields, so "sec" may be missing; (?<![a-z]) keeps "sec" from matching inside "nsec"
    sec = re.search(r"(?<![a-z])sec:\s*(\d+)", m.group(1)); nsec = re.search(r"nsec:\s*(\d+)", m.group(1))
    return (int(sec.group(1)) if sec else 0) + (int(nsec.group(1)) if nsec else 0) * 1e-9


def poses(ns):
    """name -> (x, y, z) of every dynamic model, parsed from the text form of the Pose_V message"""
    s = topic(ns, f"/world/{WORLD}/dynamic_pose/info")
    out = {}
    for blk in re.findall(r"pose\s*\{(.*?)\n\}", s, re.S):
        nm = re.search(r'name:\s*"([^"]+)"', blk); pos = re.search(r"position\s*\{([^}]*)\}", blk)
        if not (nm and pos): continue
        g = lambda k: float(re.search(rf"\b{k}:\s*([-\d.eE+]+)", pos.group(1)).group(1)) if re.search(rf"\b{k}:", pos.group(1)) else 0.0
        out[nm.group(1)] = (g("x"), g("y"), g("z"))
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("site"); ap.add_argument("build"); ap.add_argument("--variant", default="")
    ap.add_argument("--world-only", action="store_true"); ap.add_argument("--timeout", type=float, default=600, help="wall-clock limit in seconds")
    a = ap.parse_args()
    meta, tests = build_tests(a.site, a.build)
    ns, cmd, ver = ("gz", None, None) if a.world_only and not (shutil.which("gz") or shutil.which("ign")) else find_tool()
    path, out = write_world(a.build, meta, tests, a.variant, ns)
    print(f"world: {path}  ({len(tests)} test boxes)")
    if a.world_only: return
    print(f"Gazebo: {' '.join(cmd)} {ver}")
    log = open(os.path.join(out, "gazebo_server.log"), "w")
    proc = subprocess.Popen(cmd + ["-s", "-r", "-v", "3", path], stdout=log, stderr=subprocess.STDOUT)
    t0, t = time.time(), None
    try:
        while time.time() - t0 < a.timeout:
            if proc.poll() is not None: sys.exit(f"Gazebo server stopped (exit {proc.returncode}); see {log.name}")
            try: t = sim_time(ns)
            except subprocess.TimeoutExpired: t = None
            print(f"\r  wall {time.time() - t0:6.1f} s   sim {t if t is not None else 0:6.2f} s", end="", flush=True)
            if t is not None and t >= SIM_TIME: break
            time.sleep(2)
        print()
        if t is None or t < SIM_TIME: sys.exit(f"timed out before {SIM_TIME} s of simulated time; see {log.name}")
        P = poses(ns)
    finally:
        proc.terminate()
        try: proc.wait(10)
        except subprocess.TimeoutExpired: proc.kill()
    lines, fails = [], 0
    for i, t_ in enumerate(tests):
        if f"T{i}" not in P:
            fails += 1; lines.append(f'FAIL {t_["kind"]:6s} {t_["name"]:36s} no pose received'); continue
        x, y, z = P[f"T{i}"]; drift = math.hypot(x - t_["x"], y - t_["y"])
        # every box starts 0.4-0.5 m above where it should rest; it must have dropped at least 0.1 m
        # (a box on a stepped flight rests on a tread, up to ~0.3 m above the flight's mid-line)
        fell = (t_["z"] + 0.5) - z > 0.10
        if t_["flight"]:
            ya, za, yb, zb = t_["flight"]; f = min(max((y - ya) / (yb - ya), 0), 1); zexp = za + (zb - za) * f
            ok = fell and -0.1 < z - zexp < 0.3 and drift < 1.2 and min(ya, yb) - 0.3 < y < max(ya, yb) + 0.3
        else:
            zexp = t_["zt"]; ok = fell and abs(z - zexp) < 0.05 and drift < 0.05
        fails += not ok
        lines.append(f'{"OK  " if ok else "FAIL"} {t_["kind"]:6s} {t_["name"]:36s} z={z:7.3f} expected={zexp:7.3f} drift={drift:5.2f}')
    lines.append(f"TOTAL {len(tests)}  FAILS {fails}  ({' '.join(cmd)} {ver}, {SIM_TIME:.0f} s simulated, {meta['name']}_{meta['tag']}{a.variant})")
    open(os.path.join(out, "results.txt"), "w").write("\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    main()
