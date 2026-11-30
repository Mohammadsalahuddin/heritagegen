"""heritagegen.params: measured parameters with their source and status.

A site keeps every measured or sourced value in a YAML file (value, status, standard deviation, source), so the
reconstruction is traceable: changing one entry rebuilds every simulator file, and the status column tells a
reader which parts are measured and which are assumed.
"""
import yaml

STATUSES = ("measured", "sourced", "osm", "assumed")


class Params(dict):
    """dict of parameter name -> value, plus .meta (full entries), .site and .frame"""
    def __init__(self, data):
        super().__init__({k: v["value"] for k, v in data["params"].items()})
        self.meta, self.site, self.frame = data["params"], data.get("site", ""), data.get("frame", "")
        for k, v in self.meta.items():
            if v.get("status") not in STATUSES:
                raise ValueError(f"parameter {k}: status must be one of {STATUSES}")
            if not v.get("source"):
                raise ValueError(f"parameter {k}: a source is required")

    def table(self):
        """rows (name, value, status, sd, source) for reports"""
        return [(k, v["value"], v["status"], v.get("sd"), v["source"]) for k, v in self.meta.items()]


def load_params(path, overrides=None):
    """Load a parameter file. overrides (name -> value) replace values for what-if builds; by default the
    overrides set on the command line (heritagegen build --set NAME=VALUE) are applied, and each one is
    recorded in the entry's source so the output says which values were changed."""
    if overrides is None:
        from .core import S
        overrides = S.overrides
    data = yaml.safe_load(open(path))
    for k, v in overrides.items():
        if k not in data["params"]: raise KeyError(f"unknown parameter {k}")
        e = data["params"][k]; e["source"] = f"OVERRIDE {e['value']} -> {v} ({e['source']})"; e["value"] = v
    return Params(data)
