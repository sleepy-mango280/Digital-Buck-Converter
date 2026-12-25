import json
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
PARAMETER_FILE = ROOT / "config" / "parameters.json"


def load(**overrides):
    groups = json.loads(PARAMETER_FILE.read_text())
    flat = {}
    for group in groups.values():
        for name, entry in group.items():
            if name in flat:
                raise ValueError(f"duplicate parameter name: {name}")
            flat[name] = entry["value"]
    unknown = overrides.keys() - flat.keys()
    if unknown:
        raise KeyError(f"unknown parameters: {sorted(unknown)}")
    return SimpleNamespace(**(flat | overrides))


def spice_include(values):
    return "".join(f".param {k} = {float(v)!r}\n" for k, v in values.items())
