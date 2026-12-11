#!/usr/bin/env python3
"""Build the local MuJoCo environment and a kinematic view of the supplied URDF."""

import argparse
import hashlib
import math
import os
from pathlib import Path
import subprocess
import sys
from urllib.request import urlopen
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
PIP_WHEEL = "pip-25.3-py3-none-any.whl"
PIP_URL = (
    "https://files.pythonhosted.org/packages/44/3c/d717024885424591d5376220b5e836c2d5293ce2011523c9de23ff7bf068/"
    + PIP_WHEEL
)
PIP_SHA256 = "9655943313a94722b7774661c21049070f6bbb0a1516bf02f7c8d5d9201514cd"


def prepare_python():
    if sys.version_info[:2] != (3, 12):
        raise ValueError("Use Ubuntu's Python 3.12 to match ROS 2 Jazzy.")
    environment = ROOT / ".venv"
    python = environment / "bin/python"
    if not python.is_file():
        subprocess.run(
            [sys.executable, "-m", "venv", "--without-pip", "--system-site-packages", environment],
            check=True,
        )
    downloads = ROOT / ".deps" / "python"
    downloads.mkdir(parents=True, exist_ok=True)
    wheel = downloads / PIP_WHEEL
    if not wheel.is_file() or hashlib.sha256(wheel.read_bytes()).hexdigest() != PIP_SHA256:
        with urlopen(PIP_URL, timeout=30) as response:
            payload = response.read()
        if hashlib.sha256(payload).hexdigest() != PIP_SHA256:
            raise ValueError("Downloaded pip wheel has an unexpected SHA-256.")
        wheel.write_bytes(payload)
    pip_env = {
        **os.environ,
        "PYTHONPATH": str(wheel),
        "PIP_CACHE_DIR": str(downloads / "cache"),
        "PYTHONNOUSERSITE": "1",
    }
    subprocess.run(
        [
            python, "-m", "pip", "--disable-pip-version-check", "--require-virtualenv",
            "install", "--only-binary=:all:", "mujoco==3.3.7", "glfw==2.10.0", "numpy<2",
        ],
        env=pip_env,
        check=True,
    )


def transform(origin):
    if origin is None:
        return {}
    roll, pitch, yaw = (float(value) * 0.5 for value in origin.get("rpy", "0 0 0").split())
    cr, cp, cy = map(math.cos, (roll, pitch, yaw))
    sr, sp, sy = map(math.sin, (roll, pitch, yaw))
    quaternion = (
        cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy,
    )
    return {"pos": origin.get("xyz", "0 0 0"),
            "quat": " ".join(f"{value:.16g}" for value in quaternion)}


def write_model(urdf_path, output):
    urdf = ET.parse(urdf_path).getroot()
    links = {link.attrib["name"]: link for link in urdf.findall("link")}
    incoming = {joint.find("child").attrib["link"]: joint for joint in urdf.findall("joint")}
    root_links = links.keys() - incoming.keys()
    if root_links != {"base_link"}:
        raise ValueError(f"Expected a single base_link, got {sorted(root_links)}")
    mesh_directory = urdf_path.parent.parent / "meshes"
    model = ET.Element("mujoco", model="R1-7A DEX1-R pose view")
    ET.SubElement(model, "compiler", angle="radian", inertiafromgeom="false",
                  meshdir=os.path.relpath(mesh_directory, output.parent))
    ET.SubElement(model, "option", gravity="0 0 0")
    visual = ET.SubElement(model, "visual")
    ET.SubElement(visual, "headlight", ambient="0.32 0.32 0.32", diffuse="0.65 0.65 0.65")
    ET.SubElement(visual, "rgba", haze="0.08 0.10 0.14 1")
    assets = ET.SubElement(model, "asset")
    ET.SubElement(assets, "texture", name="floor_grid", type="2d", builtin="checker",
                  width="256", height="256", rgb1="0.14 0.17 0.21", rgb2="0.20 0.24 0.29")
    ET.SubElement(assets, "material", name="floor", texture="floor_grid",
                  texrepeat="4 4", reflectance="0.05")
    world = ET.SubElement(model, "worldbody")
    ET.SubElement(world, "geom", name="floor", type="plane", size="1 1 0.01",
                  material="floor", contype="0", conaffinity="0", pos="0 0 -0.003")
    ET.SubElement(world, "light", pos="0 -0.3 1.8", dir="0 0.2 -1", directional="true")

    mesh_names = {}

    def add_body(name, parent):
        joint = incoming.get(name)
        attributes = transform(joint.find("origin")) if joint is not None else {}
        body = ET.SubElement(parent, "body", name=name, **attributes)
        if joint is not None and joint.attrib["type"] != "fixed":
            joint_type = {"revolute": "hinge", "prismatic": "slide"}[joint.attrib["type"]]
            limit = joint.find("limit").attrib
            # Display-only model uses pose assignment and does not step any dynamics.
            ET.SubElement(body, "inertial", pos="0 0 0", mass="1", diaginertia="1 1 1")
            ET.SubElement(body, "joint", name=joint.attrib["name"], type=joint_type,
                          axis=joint.find("axis").attrib["xyz"], limited="true",
                          range=f"{limit['lower']} {limit['upper']}")
        for shape in links[name].findall("visual"):
            mesh = shape.find("geometry/mesh")
            if mesh is None:
                raise ValueError(f"Unexpected non-mesh visual shape for {name}")
            filename = Path(mesh.attrib["filename"]).name
            if not (mesh_directory / filename).is_file():
                raise FileNotFoundError(mesh_directory / filename)
            key = (filename, mesh.get("scale", "1 1 1"))
            if key not in mesh_names:
                mesh_name = f"mesh_{len(mesh_names)}"
                ET.SubElement(assets, "mesh", name=mesh_name, file=filename, scale=key[1])
                mesh_names[key] = mesh_name
            color = shape.find("material/color")
            rgba = color.get("rgba") if color is not None else "0.72 0.75 0.80 1"
            ET.SubElement(body, "geom", type="mesh", mesh=mesh_names[key], rgba=rgba, group="1",
                          contype="0", conaffinity="0", **transform(shape.find("origin")))
        for child, child_joint in incoming.items():
            if child_joint.find("parent").attrib["link"] == name:
                add_body(child, body)
    add_body("base_link", world)

    output.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(model)
    ET.ElementTree(model).write(output, encoding="utf-8", xml_declaration=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--urdf", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    write_model(args.urdf.resolve(), args.output.resolve())
    prepare_python()
    print(f"MuJoCo model: {args.output.resolve()}")


if __name__ == "__main__":
    main()
