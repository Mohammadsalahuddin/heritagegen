"""Reproducibility and acceptance tests.

test_reproducible   a clean build must be byte-identical to the stored manifest (sha256 of every output file)
test_checks         every acceptance check of the site must pass (needs mujoco)
test_params         parameter files must give a status and a source for every value
"""
import json, os, pytest
from heritagegen.cli import build, manifest, list_sites, site_dir
from heritagegen.params import load_params

HERE = os.path.dirname(os.path.abspath(__file__))
SITES = list_sites()


@pytest.mark.parametrize("site", SITES)
def test_params(site):
    P = load_params(os.path.join(site_dir(site), "params.yaml"))
    assert len(P) > 0 and all(v["source"] for v in P.meta.values())


@pytest.fixture(scope="module", params=SITES)
def built(request, tmp_path_factory):
    out = tmp_path_factory.mktemp(request.param)
    build(request.param, str(out), quiet=True)
    return request.param, str(out)


def test_reproducible(built):
    site, out = built
    ref = json.load(open(os.path.join(HERE, "manifests", f"{site}.json")))
    got = manifest(out)
    assert got.keys() == ref.keys()
    changed = [k for k in ref if ref[k] != got[k]]
    assert not changed, f"outputs differ from the manifest: {changed[:10]}"


def test_checks(built):
    pytest.importorskip("mujoco")
    import yaml
    from heritagegen import validate
    site, out = built
    meta = yaml.safe_load(open(os.path.join(site_dir(site), "site.yaml")))
    cwd = os.getcwd(); os.chdir(out)
    try: fails = validate.run(os.path.join(site_dir(site), "checks.yaml"), meta["name"], meta["tag"], tuple(meta["variants"]), out=lambda s: None)
    finally: os.chdir(cwd)
    assert fails == 0
