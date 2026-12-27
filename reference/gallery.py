"""Record positions and velocities for an upstream MuJoCo checkout."""
import argparse
import json
from pathlib import Path

import mujoco as mj


def sample(path):
    model = mj.MjModel.from_xml_path(str(path))
    if args.binary_dir:
        out = (args.binary_dir / path.relative_to(root)).with_suffix(".mjb")
        out.parent.mkdir(parents=True, exist_ok=True)
        mj.mj_saveModel(model, str(out))
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    mj.mj_step(model, data, nstep=2)
    mj.mj_forward(model, data)
    return dict(time=data.time, qpos=data.qpos.tolist(), qvel=data.qvel.tolist())


parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("checkout", type=Path)
parser.add_argument("output", type=Path)
parser.add_argument("--binary-dir", type=Path, help="Also save compiled MJB files here")
args = parser.parse_args()
root = args.checkout.resolve() / "model"
paths = sorted(root.rglob("*.xml"))
if not paths:
    raise SystemExit("Expected the path to a MuJoCo source checkout")
if args.binary_dir:
    order = [Path(lib._name).stem.removeprefix("lib").removesuffix("_plugin")
             for lib in mj.PLUGIN_HANDLES]
    print("Plugin registration order", ",".join(order))
samples = {path.relative_to(root).as_posix(): sample(path) for path in paths}
args.output.parent.mkdir(parents=True, exist_ok=True)
with open(args.output, "w", encoding="utf-8") as output:
    json.dump(dict(version=mj.mj_versionString(), samples=samples), output, allow_nan=False)
print(f"Recorded {len(samples)} models with MuJoCo {mj.mj_versionString()}")
