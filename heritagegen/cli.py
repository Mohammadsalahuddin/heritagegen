"""heritagegen command line.

  heritagegen sites                                   list the bundled sites
  heritagegen build SITE --out DIR [--stairs steps|ramp|both] [--flat] [--set NAME=VALUE ...]
  heritagegen check SITE --out DIR                    run the site's acceptance checks on a build
  heritagegen params SITE                             print the parameter table (value, status, sd, source)
"""
import argparse, os, sys, runpy, hashlib, time

from . import core, __version__

SITES_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sites")


def site_dir(site):
    d = os.path.join(SITES_DIR, site)
    if not os.path.isfile(os.path.join(d, "build.py")):
        sys.exit(f"unknown site '{site}'. Bundled sites: {', '.join(list_sites())}")
    return d


def list_sites():
    return sorted(s for s in os.listdir(SITES_DIR) if os.path.isfile(os.path.join(SITES_DIR, s, "build.py")))


def build(site, out, stairs="both", textured=True, quiet=False, overrides=None):
    """Build one site into out. Steps are built before ramps: the ramp build reuses every mesh that is identical."""
    d = site_dir(site); os.makedirs(out, exist_ok=True); cwd = os.getcwd(); os.chdir(out)
    try:
        if textured and os.path.isfile(os.path.join(d, "textures.py")):
            runpy.run_path(os.path.join(d, "textures.py"), run_name="heritagegen_textures")
        for variant in (["steps", "ramp"] if stairs == "both" else [stairs]):
            t0 = time.time()
            core.S.reset(stairs=variant, textured=textured, overrides=overrides)
            runpy.run_path(os.path.join(d, "build.py"), run_name="heritagegen_site")
            if not quiet: print(f"[{site}/{variant}] {len(core.B)} elements, {len(core.ROOMS)} rooms/places, {time.time() - t0:.1f} s")
    finally:
        os.chdir(cwd)


def yaml_value(v):
    import yaml
    return yaml.safe_load(v)


def manifest(out):
    """sha256 of every file in a build folder (used by the reproducibility test)"""
    h = {}
    for root, _, files in os.walk(out):
        for f in sorted(files):
            p = os.path.join(root, f); h[os.path.relpath(p, out)] = hashlib.sha256(open(p, "rb").read()).hexdigest()
    return dict(sorted(h.items()))


def main(argv=None):
    ap = argparse.ArgumentParser(prog="heritagegen", description="Parametric multi-simulator digital twins of heritage buildings")
    ap.add_argument("--version", action="version", version=f"heritagegen {__version__}")
    sp = ap.add_subparsers(dest="cmd", required=True)
    sp.add_parser("sites")
    b = sp.add_parser("build"); b.add_argument("site"); b.add_argument("--out", required=True)
    b.add_argument("--stairs", choices=["steps", "ramp", "both"], default="both"); b.add_argument("--flat", action="store_true")
    b.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="override a parameter (what-if builds)")
    c = sp.add_parser("check"); c.add_argument("site"); c.add_argument("--out", required=True)
    p = sp.add_parser("params"); p.add_argument("site")
    a = ap.parse_args(argv)
    if a.cmd == "sites": print("\n".join(list_sites()))
    elif a.cmd == "build":
        ov = {k: yaml_value(v) for k, v in (x.split("=", 1) for x in a.set)}
        build(a.site, a.out, a.stairs, not a.flat, overrides=ov)
    elif a.cmd == "check":
        from . import validate
        d = site_dir(a.site)
        import yaml
        meta = yaml.safe_load(open(os.path.join(d, "site.yaml")))
        cwd = os.getcwd(); os.chdir(a.out)
        try: fails = validate.run(os.path.join(d, "checks.yaml"), meta["name"], meta["tag"], tuple(meta.get("variants", ["", "_ramp"])))
        finally: os.chdir(cwd)
        sys.exit(1 if fails else 0)
    elif a.cmd == "params":
        from .params import load_params
        P = load_params(os.path.join(site_dir(a.site), "params.yaml"))
        for k, v, st, sd, src in P.table(): print(f"{k:18s} {v!s:>8} {st:9s} {'' if sd is None else '±' + str(sd):7s} {src}")


if __name__ == "__main__":
    main()
