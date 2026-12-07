"""Noise-scaled copies of PX4's Gazebo models, without touching PX4's files.

Every <stddev> and <dynamic_bias_stddev> in the model's model.sdf is multiplied by k (Gazebo-simulated sensors:
IMU gyro/accel and barometer; GPS, magnetometer and airspeed are simulated inside PX4 and are NOT affected).
Only model.sdf + model.config are stored in the project (experiments/sils/models/<batch>/<model>/); in the
container the mesh/material folders are symlinked to PX4's originals. start_sitl.sh puts the directory first on
GZ_SIM_RESOURCE_PATH, so Gazebo resolves model://<model> to the copy.
"""
import os
import re
import shutil
import subprocess

PX4_MODELS = os.path.expanduser("~/px4_work/PX4-Autopilot/Tools/simulation/gz/models")
CONT_PX4_MODELS = "/root/px4_work/PX4-Autopilot/Tools/simulation/gz/models"
MODEL_FOR = {"quadrotor": "x500_base", "fixedwing": "rc_cessna"}
_TAG = re.compile(r"<(stddev|dynamic_bias_stddev)>\s*([-+0-9.eE]+)\s*</\1>")


def scale_sdf(text, k):
    """Return (text with all noise standard deviations multiplied by k, number of values changed)."""
    count = 0

    def rep(m):
        nonlocal count
        count += 1
        return f"<{m.group(1)}>{float(m.group(2)) * k:.6g}</{m.group(1)}>"

    return _TAG.sub(rep, text), count


def prepare_models(vehicle, k, batch, root, container):
    """Create the scaled model locally and in the container; return the container models directory."""
    name = MODEL_FOR[vehicle]
    src = os.path.join(PX4_MODELS, name)
    local = os.path.join(root, "experiments", "sils", "models", batch, name)
    os.makedirs(local, exist_ok=True)
    with open(os.path.join(src, "model.sdf")) as fh:
        sdf, n = scale_sdf(fh.read(), k)
    if n == 0:
        raise RuntimeError(f"no noise tags found in {src}/model.sdf")
    with open(os.path.join(local, "model.sdf"), "w") as fh:
        fh.write(sdf)
    shutil.copy(os.path.join(src, "model.config"), local)

    cont_base = f"/root/honours_models/{batch}"
    cont_dir = f"{cont_base}/{name}"
    subprocess.run(["docker", "exec", container, "bash", "-c", f"rm -rf {cont_dir} && mkdir -p {cont_dir}"],
                   check=True)
    for f in ("model.sdf", "model.config"):
        subprocess.run(["docker", "cp", os.path.join(local, f), f"{container}:{cont_dir}/{f}"],
                       check=True, stdout=subprocess.DEVNULL)
    links = " && ".join(f"ln -s {CONT_PX4_MODELS}/{name}/{e} {cont_dir}/{e}"
                        for e in sorted(os.listdir(src)) if e not in ("model.sdf", "model.config"))
    if links:
        subprocess.run(["docker", "exec", container, "bash", "-c", links], check=True)
    return cont_base, n
