"""Webots load test for a heritagegen build.

Creates <build>/loadtest/ with a copy of the Webots world plus one 0.5 x 0.4 x 0.2 m, 10 kg test box per room,
named place and flight from the site's checks.yaml, and a supervisor controller (Python) that waits 8 s of
simulated time and checks where every box came to rest, with the same criteria as `heritagegen check`.

  python tools/webots_loadtest.py ahsan_manzil build/ahsan [--variant _ramp]

Open <build>/loadtest/worlds/<name>_<tag><variant>_loadtest.wbt in Webots and press Run; the results are printed
in the console and written to <build>/loadtest/results.txt.
"""
import argparse, json, os, re
import yaml
from heritagegen.cli import site_dir

CONTROLLER = '''import json, math, os
from controller import Supervisor
sup = Supervisor(); dt = int(sup.getBasicTimeStep())
here = os.path.dirname(os.path.abspath(__file__))
T = json.load(open(os.path.join(here, "tests.json")))
while sup.step(dt) != -1 and sup.getTime() < 8.0: pass
lines, fails = [], 0
for i, t in enumerate(T):
    n = sup.getFromDef(f"T{i}"); p = n.getPosition(); v = n.getVelocity()
    drift = math.hypot(p[0] - t["x"], p[1] - t["y"]); speed = math.sqrt(sum(c * c for c in v[:3]))
    if t["flight"]:
        ya, za, yb, zb = t["flight"]; f = min(max((p[1] - ya) / (yb - ya), 0), 1); zexp = za + (zb - za) * f
        ok = abs(p[2] - zexp) < 0.4 and drift < 1.2 and min(ya, yb) - 0.3 < p[1] < max(ya, yb) + 0.3
    else:
        zexp = t["zt"]; ok = abs(p[2] - zexp) < 0.05 and drift < 0.05
    fails += not ok
    lines.append(f'{"OK  " if ok else "FAIL"} {t["kind"]:6s} {t["name"]:36s} z={p[2]:7.3f} expected={zexp:7.3f} drift={drift:5.2f} speed={speed:5.3f}')
lines.append(f"TOTAL {len(T)}  FAILS {fails}  (Webots {sup.getTime():.1f} s simulated)")
open(os.path.join(here, "..", "..", "results.txt"), "w").write("\\n".join(lines) + "\\n")
print("\\n".join(lines))
sup.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)
'''


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("site"); ap.add_argument("build"); ap.add_argument("--variant", default="")
    a = ap.parse_args()
    d = site_dir(a.site); meta = yaml.safe_load(open(os.path.join(d, "site.yaml"))); C = yaml.safe_load(open(os.path.join(d, "checks.yaml")))
    name, tag = meta["name"], meta["tag"]
    R = json.load(open(os.path.join(a.build, f"rooms_{tag}.json"))); LV = R["levels"]
    z_ = lambda v: LV[v] if isinstance(v, str) else float(v)
    tests, ovr = [], C.get("room_drop_overrides", {})
    for r in R["rooms"]:
        x, y = ovr.get(f'{r["floor"]}/{r["name"]}', r["centre"]); tests.append(dict(kind="room", name=f'{r["floor"]} {r["name"]}', x=x, y=y, z=r["z"], zt=r["z"] + 0.1, flight=None))
    for nm, (x, y, z) in C.get("points", {}).items(): tests.append(dict(kind="point", name=nm, x=x, y=y, z=z_(z), zt=z_(z) + 0.1, flight=None))
    for nm, (x, y, ya, za, yb, zb) in C.get("flights", {}).items():
        za, zb = z_(za), z_(zb); z0 = za + (zb - za) * (y - ya) / (yb - ya)
        tests.append(dict(kind="flight", name=nm, x=x, y=y, z=z0 - 0.1, zt=None, flight=[ya, za, yb, zb]))
    w = open(os.path.join(a.build, f"{name}_{tag}{a.variant}.wbt")).read()
    w = re.sub(r'url "([^"]+\.obj)"', r'url "../../\1"', w); w = re.sub(r'url \[ "(tex/[^"]+)" \]', r'url [ "../../\1" ]', w)
    for i, t in enumerate(tests):
        w += (f'DEF T{i} Solid {{\n  translation {t["x"]:.3f} {t["y"]:.3f} {t["z"] + 0.5:.3f}\n  name "test_{i}"\n'
              f'  children [ Shape {{ appearance PBRAppearance {{ baseColor 0.1 0.3 0.8 roughness 0.5 metalness 0 }} geometry DEF TB{i} Box {{ size 0.5 0.4 0.2 }} }} ]\n'
              f'  boundingObject USE TB{i}\n  physics Physics {{ density -1 mass 10 }}\n}}\n')
    w += 'Robot {\n  name "drop_logger"\n  controller "drop_logger"\n  supervisor TRUE\n}\n'
    lt = os.path.join(a.build, "loadtest"); os.makedirs(os.path.join(lt, "worlds"), exist_ok=True); os.makedirs(os.path.join(lt, "controllers", "drop_logger"), exist_ok=True)
    open(os.path.join(lt, "worlds", f"{name}_{tag}{a.variant}_loadtest.wbt"), "w").write(w)
    open(os.path.join(lt, "controllers", "drop_logger", "drop_logger.py"), "w").write(CONTROLLER)
    json.dump(tests, open(os.path.join(lt, "controllers", "drop_logger", "tests.json"), "w"), indent=0)
    print(f"{len(tests)} test boxes -> {lt}")


if __name__ == "__main__":
    main()
