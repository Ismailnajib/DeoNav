#!/usr/bin/env python3
"""Build the rover look of the DeoNav robot from the Gazebo Fuel model in the workspace folder "Robo Rover".

The source model (NUS SEDS omnidirectional ground vehicle, Open Robotics) is one static visual mesh: no
collision, mass, joints or sensors. This script keeps its look and leaves the physics to
description/deonav_rover.urdf.xacro (same drive, LiDAR, IMU and Nav2 tuning as the box robot):

  models/rover/meshes/rover_body.dae          body + the four axle/servo blocks (fixed to base_link)
  models/rover/meshes/rover_wheel_XX.dae      one wheel each (fl, fr, bl, br), centred on its axle so it can turn
  models/rover/materials/textures/*.jpg       the textures (the meshes point to ../materials/textures/)
  description/rover_dims.xacro                scale and positions used by deonav_rover.urdf.xacro

The rover is scaled so that its wheel radius equals the drive wheel radius (0.05 m), turned so that its front
(+Y in the mesh) faces +X (ROS convention), and placed so that the wheel axles are at the height of base_link.

    python3 tools/make_rover.py                      # source: <workspace>/Robo Rover
    python3 tools/make_rover.py --src "/path/to/Robo Rover"
"""
import argparse
import copy
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

NS = "http://www.collada.org/2005/11/COLLADASchema"
N = {"c": NS}
ET.register_namespace("", NS)
PKG = Path(__file__).resolve().parents[1]
WORKSPACE = PKG.parents[1]
WHEEL_RADIUS = 0.05                      # radius of the drive wheels in deonav_rover.urdf.xacro (m)
PUCK_Z = 9.0                             # file units (cm): above this height the body is the LiDAR puck only
WHEELS = {"fl": "WheelFL", "fr": "WheelFR", "bl": "WheelBL", "br": "WheelBR"}


def node_matrix(node):
    M = np.eye(4)
    for ch in node:
        tag = ch.tag.split("}")[1]
        if tag == "matrix":
            M = M @ np.array(ch.text.split(), float).reshape(4, 4)
        elif tag == "translate":
            T = np.eye(4)
            T[:3, 3] = np.array(ch.text.split(), float)
            M = M @ T
        elif tag in ("rotate", "scale", "lookat", "skew"):
            raise SystemExit(f"unsupported transform <{tag}> in node {node.get('name')}")
    return M


def positions(root, gid):
    geo = root.find(f".//c:library_geometries/c:geometry[@id='{gid}']", N)
    for s in geo.findall(".//c:source", N):
        if "position" in s.get("id", "").lower():
            return np.array(s.find("c:float_array", N).text.split(), float).reshape(-1, 3)
    raise SystemExit(f"no positions in geometry {gid}")


def world_vertices(root):
    """name -> vertices in the scene frame (file units), following the node hierarchy."""
    out = {}

    def walk(node, P):
        M = P @ node_matrix(node)
        ig = node.find("c:instance_geometry", N)
        if ig is not None:
            v = positions(root, ig.get("url")[1:])
            out[node.get("name")] = (np.c_[v, np.ones(len(v))] @ M.T)[:, :3]
        for ch in node.findall("c:node", N):
            walk(ch, M)

    for n in root.find(".//c:visual_scene", N).findall("c:node", N):
        walk(n, np.eye(4))
    return out


def write_part(tree, keep, out, shift=None):
    """Copy of the scene with only the nodes in `keep` drawn (their parents stay as transforms only);
    `shift` (file units) is added after all transforms, e.g. to centre a wheel on its axle."""
    t = copy.deepcopy(tree)
    root = t.getroot()
    scene = root.find(".//c:visual_scene", N)

    def prune(node):
        """Keep the node if it or a descendant is kept; drop the geometry of nodes not kept."""
        children = node.findall("c:node", N)
        alive = [ch for ch in children if prune(ch)]
        for ch in children:
            if ch not in alive:
                node.remove(ch)
        if node.get("name") not in keep:
            ig = node.find("c:instance_geometry", N)
            if ig is not None:
                node.remove(ig)
        return node.get("name") in keep or bool(alive)

    for n in scene.findall("c:node", N):
        if not prune(n):
            scene.remove(n)
    used = {ig.get("url")[1:] for ig in scene.iter(f"{{{NS}}}instance_geometry")}
    lib = root.find(".//c:library_geometries", N)
    for g in lib.findall("c:geometry", N):
        if g.get("id") not in used:
            lib.remove(g)
    if shift is not None:
        wrap = ET.Element(f"{{{NS}}}node", {"name": "centre", "id": "centre"})
        tr = ET.SubElement(wrap, f"{{{NS}}}translate")
        tr.text = " ".join(f"{v:.6f}" for v in shift)
        for n in scene.findall("c:node", N):
            scene.remove(n)
            wrap.append(n)
        scene.append(wrap)
    t.write(out, xml_declaration=True, encoding="utf-8")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--src", default=str(WORKSPACE / "Robo Rover"))
    a = ap.parse_args()
    src = Path(a.src)
    dae = src / "meshes" / "ogv.dae"
    tree = ET.parse(dae)
    root = tree.getroot()
    unit = float(root.find("c:asset/c:unit", N).get("meter"))
    assert root.find("c:asset/c:up_axis", N).text == "Z_UP"
    V = world_vertices(root)

    # wheel centres and radius (file units)
    centre = {k: (V[n].min(0) + V[n].max(0)) / 2 for k, n in WHEELS.items()}
    radius = np.mean([(V[n].max(0) - V[n].min(0))[2] / 2 for n in WHEELS.values()])
    scale = WHEEL_RADIUS / (radius * unit)
    k = scale * unit                     # file units -> metres in the robot
    C = np.array(list(centre.values()))
    mx, my, mz = (C.min(0) + C.max(0)) / 2
    # robot = Rz(-90 deg) * (k * p) + t : mesh +Y (front) -> robot +X, mesh +X (right side) -> robot -Y
    t = np.array([-k * my, k * mx, -k * mz])

    def to_robot(p):
        return np.array([k * p[1], -k * p[0], k * p[2]]) + t

    allv = np.vstack(list(V.values()))
    lo, hi = allv.min(0), allv.max(0)
    length, width = k * (hi[1] - lo[1]), k * (hi[0] - lo[0])
    body = V["Body"]
    puck = body[body[:, 2] >= PUCK_Z]
    ext = puck.max(0) - puck.min(0)
    assert len(puck) > 100 and ext[0] < 4 and ext[1] < 4, f"puck not found (extent {ext})"
    pc = (puck.min(0) + puck.max(0)) / 2
    lidar = to_robot(pc)
    deck_top = to_robot(np.array([0, 0, body[body[:, 2] < PUCK_Z][:, 2].max()]))[2]
    top = to_robot(np.array([0, 0, hi[2]]))[2]

    out = PKG / "models" / "rover"
    (out / "meshes").mkdir(parents=True, exist_ok=True)
    (out / "materials" / "textures").mkdir(parents=True, exist_ok=True)
    for f in (src / "materials" / "textures").glob("*.jpg"):
        shutil.copy2(f, out / "materials" / "textures" / f.name)
    write_part(tree, {"Body", "AxelFR", "AxelFL", "AxelBR", "AxelBL"}, out / "meshes" / "rover_body.dae")
    for key, name in WHEELS.items():
        write_part(tree, {name}, out / "meshes" / f"rover_wheel_{key}.dae", shift=-centre[key])

    def xyz(v):
        return " ".join(f"{(0.0 if abs(x) < 5e-5 else x):.4f}" for x in v)

    props = {"rover_scale": f"{scale:.5f}", "rover_body_xyz": xyz(t),
             "rover_length": f"{length:.4f}", "rover_width": f"{width:.4f}",
             "rover_deck_top": f"{deck_top:.4f}", "rover_top": f"{top:.4f}", "rover_lidar_xyz": xyz(lidar)}
    for key in WHEELS:
        props[f"rover_wheel_{key}_xyz"] = xyz(to_robot(centre[key]))
    lines = ['<?xml version="1.0"?>',
             "<!-- Generated by tools/make_rover.py from the Fuel model in \"Robo Rover\": do not edit by hand.",
             "     Positions are in base_link (x forward, y left, z up; base_link is at the wheel-axle height). -->",
             '<robot xmlns:xacro="http://www.ros.org/wiki/xacro">']
    lines += [f'  <xacro:property name="{n}" value="{v}"/>' for n, v in props.items()]
    lines.append("</robot>")
    (PKG / "description" / "rover_dims.xacro").write_text("\n".join(lines) + "\n")
    for n, v in props.items():
        print(f"{n:22s} {v}")
    print(f"wrote {out} and description/rover_dims.xacro")


if __name__ == "__main__":
    main()
