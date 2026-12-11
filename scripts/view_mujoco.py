#!/usr/bin/env python3
"""Load the R1-7a right arm in MuJoCo."""

import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco


MESH_DIR = Path(__file__).resolve().parents[1] / "urdf" / "meshes"
# The SDK bundles this revision with corrected finger inertial parameters.
URDF_PATH = MESH_DIR / "R1-7a-DEX1-R-2.urdf"


def load_model():
    robot = ET.parse(URDF_PATH).getroot()
    extension = ET.SubElement(robot, "mujoco")
    ET.SubElement(extension, "compiler", discardvisual="false", strippath="false")

    assets = {}
    for mesh in robot.iter("mesh"):
        filename = Path(mesh.attrib["filename"]).name
        mesh.set("filename", filename)
        if filename not in assets:
            assets[filename] = (MESH_DIR / filename).read_bytes()

    return mujoco.MjModel.from_xml_string(
        ET.tostring(robot, encoding="unicode"), assets
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="load and step without a window")
    args = parser.parse_args()

    model = load_model()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    print(
        f"MuJoCo {mujoco.__version__}: {model.njnt} joints, {model.nmesh} meshes, "
        f"{model.nu} actuators",
        flush=True,
    )
    if args.check:
        mujoco.mj_step(model, data, nstep=100)
        if data.warning.number.any():
            raise RuntimeError(f"MuJoCo simulation warnings: {data.warning.number}")
        print(f"Simulation advanced to {data.time:.3f} s")
        return

    from mujoco import viewer

    viewer.launch(model, data)


if __name__ == "__main__":
    main()
