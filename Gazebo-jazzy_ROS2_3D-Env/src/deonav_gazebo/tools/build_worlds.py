#!/usr/bin/env python3
"""Generate the Gazebo worlds, the Nav2 maps and the layout files of S, M and C from env2d/envs.py.

    cd ontology-llm
    bin/python3 Gazebo-jazzy_ROS2_3D-Env/src/deonav_gazebo/tools/build_worlds.py          # S, M and C
    bin/python3 Gazebo-jazzy_ROS2_3D-Env/src/deonav_gazebo/tools/build_worlds.py S        # one environment
    bin/python3 Gazebo-jazzy_ROS2_3D-Env/src/deonav_gazebo/tools/build_worlds.py --opacity 0.5   # softer colours

The geometry is the one of the 2D plans (env2d/build.py, draw_plan): walls on the edges of the space
rectangles, openings of 1.0 m for doors, the full overlap for open corridor junctions, the junction width
for gates and blockable passages, 1.8 m for the entrance and the exit. Nothing is changed in env2d or kg.

Outputs (in the package):
    worlds/env_X.sdf           Gazebo Harmonic world: floor colours, walls, corridor obstacles, markers
    worlds/env_X_labels.sdf    the same world with the names of the spaces on the floor (tools/floor_labels.py):
                               soft colours of the 2D plans, room and corridor names, gate and passage labels,
                               Entrance / Exit mats; visual only, everything else identical to env_X.sdf
    worlds/media/env_X/*.png   the floor textures of env_X_labels.sdf
    worlds/env_X.gui.config    Gazebo GUI layout with a camera that shows the whole building
    worlds/env_X_labels.gui.config   the same, with a steeper camera for the labelled world
    maps/env_X.pgm|.yaml       Nav2 map (0.05 m): walls and corridor obstacles; every gate drawn open
    models/env_X/dyn_*.sdf     closed gate / blocking object of each gate and blockable passage, spawned at
                               run time when the state of the situation says closed / blocked
    layouts/env_X.json         spaces, connections, openings, walls, targets, start pose, map metadata
"""
import argparse
import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import yaml

PKG = Path(__file__).resolve().parents[1]


def find_root():
    env = os.environ.get("DEONAV_ROOT")
    if env:
        return Path(env)
    for p in Path(__file__).resolve().parents:
        if (p / "env2d" / "envs.py").exists() and (p / "kg" / "query.py").exists():
            return p
    sys.exit("ontology-llm root not found: set DEONAV_ROOT")


ROOT = find_root()
sys.path.insert(0, str(ROOT / "env2d"))
from envs import ENVS, CORR_KINDS  # noqa: E402
from build import subtract, targets, FILL  # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parent))
import floor_labels  # noqa: E402

T = 0.15            # wall thickness (as in the PyRoboSim worlds)
H = 2.2             # wall height
RES = 0.05          # map resolution
OBST_H = {"bench": 0.45, "trolley": 1.0, "vending_machine": 1.8, "plant": 1.2, "bin": 0.8, "pallet": 1.1,
          "cart": 1.0}
TOL = 1e-6


def rgb(hexcol, k=1.0):
    return " ".join(f"{min(1.0, int(hexcol[i:i + 2], 16) / 255 * k):.3f}" for i in (1, 3, 5))


# ------------------------------------------------------------------ geometry
def wall_lines(env):
    """Solid wall intervals per line, with the cuts of draw_plan (env2d/build.py)."""
    doors, juncs = env.connections()
    lines = {}
    for s in env.spaces:
        for side in "NSEW":
            o, c, a, b = env.edge(s["r"], side)
            cuts = []
            for d in doors + juncs:
                if d["o"] == o and abs(d["c"] - c) < TOL and (d["a"] == s["id"] or d["b"] == s["id"]):
                    if "lo" in d and not d.get("label"):
                        cuts.append((d["lo"], d["hi"]))
                    else:
                        w = d["width"] if "lo" in d else 1.0
                        cuts.append((d["m"] - w / 2, d["m"] + w / 2))
            for pt in (env.entrance, env.exit):
                x, y, dr = pt
                if dr in ("W", "E") and o == "v" and abs(c - (s["r"][0] if dr == "W" else s["r"][2])) < TOL \
                        and side == dr and s["r"][1] <= y <= s["r"][3]:
                    cuts.append((y - 0.9, y + 0.9))
            for p, q in subtract((a, b), cuts):
                lines.setdefault((o, round(c, 4)), []).append((p, q))
    merged = {}
    for k, ivs in lines.items():
        ivs.sort()
        out = []
        for p, q in ivs:
            if out and p <= out[-1][1] + TOL:
                out[-1] = (out[-1][0], max(out[-1][1], q))
            else:
                out.append((p, q))
        merged[k] = out
    return merged


def wall_boxes(env):
    """Boxes (cx, cy, sx, sy). An end that meets a perpendicular wall is extended by T/2 to close the corner."""
    lines = wall_lines(env)

    def covered(o, c, t):
        return any(p - TOL <= t <= q + TOL for p, q in lines.get((o, round(c, 4)), []))

    boxes = []
    for (o, c), ivs in lines.items():
        perp = "v" if o == "h" else "h"
        for p, q in ivs:
            p2 = p - (T / 2 if covered(perp, p, c) else 0)
            q2 = q + (T / 2 if covered(perp, q, c) else 0)
            if o == "h":
                boxes.append([round((p2 + q2) / 2, 4), c, round(q2 - p2, 4), T])
            else:
                boxes.append([c, round((p2 + q2) / 2, 4), T, round(q2 - p2, 4)])
    return boxes


def connections(env):
    doors, juncs = env.connections()
    out = []
    for d in doors + juncs:
        if "lo" in d:
            kind = "blockable" if d["blockable"] else ("gate" if d["label"] else "open")
            lo, hi = (d["lo"], d["hi"]) if kind == "open" else (d["m"] - d["width"] / 2, d["m"] + d["width"] / 2)
        else:
            kind, lo, hi = "door", d["m"] - 0.5, d["m"] + 0.5
        c = d["c"]
        opening = [lo, c - 0.3, hi, c + 0.3] if d["o"] == "h" else [c - 0.3, lo, c + 0.3, hi]
        out.append(dict(id=d["id"], a=d["a"], b=d["b"], o=d["o"], c=c, m=d["m"], width=round(hi - lo, 4),
                        lo=round(lo, 4), hi=round(hi, 4), kind=kind, label=d.get("label"),
                        opening=[round(v, 4) for v in opening]))
    return out


# ------------------------------------------------------------------ SDF pieces
def box_model(name, cx, cy, sx, sy, sz, color, z0=0.0, collide=True, yaw=0.0, static=True):
    col = (f"<collision name='c'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>"
           if collide else "")
    return (f"<model name='{name}'><static>{'true' if static else 'false'}</static>"
            f"<pose>{cx} {cy} {z0 + sz / 2} 0 0 {yaw}</pose><link name='link'>{col}"
            f"<visual name='v'><cast_shadows>false</cast_shadows><geometry><box><size>{sx} {sy} {sz}</size>"
            f"</box></geometry><material><ambient>{color} 1</ambient><diffuse>{color} 1</diffuse></material>"
            f"</visual></link></model>")


def visual_box(name, cx, cy, sx, sy, sz, color, z0=0.0):
    return (f"<visual name='{name}'><pose>{cx} {cy} {z0 + sz / 2} 0 0 0</pose><cast_shadows>false</cast_shadows>"
            f"<geometry><box><size>{sx} {sy} {sz}</size></box></geometry><material><ambient>{color} 1</ambient>"
            f"<diffuse>{color} 1</diffuse></material></visual>")


def world_sdf(env, name, boxes, conns, floor=None, extra=()):
    """floor: {space id: visual} to replace the plain floor colours (labelled world); extra: further floor visuals."""
    parts = []
    # floor colours and opening markers: visual only, in one static model
    vis = []
    for s in env.spaces:
        if floor:
            vis.append(floor[s["id"]])
            continue
        x0, y0, x1, y1 = s["r"]
        vis.append(visual_box(f"floor_{s['id']}", (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0, 0.004,
                              rgb(FILL[s["kind"]], 0.95), z0=0.001))
    for cn in conns:
        if cn["kind"] == "open":
            continue
        col = {"door": "0.12 0.14 0.16", "gate": "0.77 0.19 0.19", "blockable": "0.87 0.42 0.13"}[cn["kind"]]
        if cn["o"] == "h":
            vis.append(visual_box(f"mark_{cn['id']}", (cn["lo"] + cn["hi"]) / 2, cn["c"], cn["width"], 0.24, 0.004,
                                  col, z0=0.003))
        else:
            vis.append(visual_box(f"mark_{cn['id']}", cn["c"], (cn["lo"] + cn["hi"]) / 2, 0.24, cn["width"], 0.004,
                                  col, z0=0.003))
    for pt, col in ((env.entrance, "0.18 0.52 0.35"), (env.exit, "0.77 0.19 0.19")):
        x, y, dr = pt
        vis.append(f"<visual name='pt_{dr}_{x}'><pose>{x} {y} 0.004 0 0 0</pose><geometry><cylinder>"
                   f"<radius>0.45</radius><length>0.004</length></cylinder></geometry><material><ambient>{col} 1"
                   f"</ambient><diffuse>{col} 1</diffuse></material></visual>")
    vis.extend(extra)
    parts.append(f"<model name='floor_plan'><static>true</static><link name='link'>{''.join(vis)}</link></model>")
    # walls: one static model, one collision + visual per box
    wl = []
    for i, (cx, cy, sx, sy) in enumerate(boxes):
        wl.append(f"<collision name='c{i}'><pose>{cx} {cy} {H / 2} 0 0 0</pose><geometry><box><size>{sx} {sy} {H}"
                  f"</size></box></geometry></collision>")
        wl.append(f"<visual name='v{i}'><pose>{cx} {cy} {H / 2} 0 0 0</pose><geometry><box><size>{sx} {sy} {H}"
                  f"</size></box></geometry><material><ambient>0.80 0.80 0.78 1</ambient><diffuse>0.86 0.86 0.84 1"
                  f"</diffuse></material></visual>")
    parts.append(f"<model name='walls'><static>true</static><link name='link'>{''.join(wl)}</link></model>")
    # corridor obstacles (narrow the corridor, still passable): taller than the LiDAR plane (about 0.24 m)
    for ob in env.obstacles:
        dx, dy = ob["dims"]
        parts.append(box_model(f"obst_{ob['id']}", ob["x"], ob["y"], dx, dy, OBST_H[ob["category"]],
                               "0.87 0.42 0.13"))
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{name}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.85 0.88 0.92 1</background>
      <grid>false</grid>
      <shadows>false</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 30 0 0 0</pose>
      <diffuse>0.9 0.9 0.9 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.4 0.2 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
          <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface></collision>
        <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>400 400</size></plane></geometry>
          <material><ambient>0.55 0.57 0.6 1</ambient><diffuse>0.55 0.57 0.6 1</diffuse></material></visual>
      </link>
    </model>
    {chr(10).join('    ' + p for p in parts)}
  </world>
</sdf>
"""


def dyn_models(env, key, conns, states):
    """One SDF per gate / blockable passage: a closed door leaf, or the object that blocks the passage."""
    about = {d["about"]: (v, d["values"]) for v, d in states.items()}
    out = []
    mdir = PKG / "models" / f"env_{key}"
    mdir.mkdir(parents=True, exist_ok=True)
    for cn in conns:
        if cn["kind"] not in ("gate", "blockable"):
            continue
        var, values = about.get(cn["id"], (None, []))
        active = "blocked" if cn["kind"] == "blockable" else "closed"
        if active not in values:
            active = None
        mid = (cn["lo"] + cn["hi"]) / 2
        cx, cy = (mid, cn["c"]) if cn["o"] == "h" else (cn["c"], mid)
        yaw = 0.0 if cn["o"] == "h" else math.pi / 2
        name = f"dyn_{cn['id']}"
        if cn["kind"] == "gate":
            sx, sy, sz, col = cn["width"] + 0.04, 0.08, H, "0.77 0.19 0.19"
        else:   # cleaning cart, trolley, ladder, pallet ... standing across the passage
            sx, sy, sz, col = cn["width"] + 0.04, 0.7, 1.0, "0.95 0.70 0.20"
        sdf = (f"<?xml version='1.0'?>\n<sdf version='1.9'>"
               f"{box_model(name, round(cx, 4), round(cy, 4), round(sx, 4), sy, sz, col, yaw=round(yaw, 6))}</sdf>\n")
        p = mdir / f"{name}.sdf"
        p.write_text(sdf)
        bx = [round(cx, 4), round(cy, 4), round(sx, 4), sy] if cn["o"] == "h" else \
            [round(cx, 4), round(cy, 4), sy, round(sx, 4)]
        out.append(dict(id=cn["id"], kind=cn["kind"], label=cn["label"], state=var, active_value=active,
                        name=name, model=str(p.relative_to(PKG)), box=bx))
    return out


def gui_config(cx, cy, W, Hh, pitch=0.95):
    """Default Gazebo GUI with a camera that frames the whole building (oblique view from the south).
    The labelled worlds use a steeper view (pitch 1.1 rad): less of the floor names is hidden behind the walls."""
    src = None
    for d in os.environ.get("GZ_CONFIG_PATH", "").split(":") + ["/opt/ros/jazzy/opt/gz_sim_vendor/share/gz"]:
        p = Path(d) / "gz-sim8" / "gui" / "gui.config"
        if d and p.exists():
            src = p
            break
    if src is None:
        return None
    txt = src.read_text()
    d = 0.75 * max(W, 1.7 * Hh)
    pose = f"{cx:.2f} {cy - d * math.cos(pitch):.2f} {d * math.sin(pitch):.2f} 0 {pitch} 1.5708"
    txt = txt.replace("<camera_pose>-6 0 6 0 0.5 0</camera_pose>", f"<camera_pose>{pose}</camera_pose>")
    return txt.replace('show_again="true"', 'show_again="false"')


# ------------------------------------------------------------------ map
def rasterize(env, boxes, conns):
    xs = [v for s in env.spaces for v in (s["r"][0], s["r"][2])]
    ys = [v for s in env.spaces for v in (s["r"][1], s["r"][3])]
    x0, y0 = math.floor(min(xs) - 1.5), math.floor(min(ys) - 1.5)
    x1, y1 = math.ceil(max(xs) + 1.5), math.ceil(max(ys) + 1.5)
    w, h = int(round((x1 - x0) / RES)), int(round((y1 - y0) / RES))
    cxs = x0 + (np.arange(w) + 0.5) * RES
    cys = y0 + (np.arange(h) + 0.5) * RES
    X, Y = np.meshgrid(cxs, cys)            # row 0 = lowest y
    grid = np.full((h, w), 205, np.uint8)   # unknown outside the building

    def fill(bx0, by0, bx1, by1, val, grow=0.0):
        m = (X >= bx0 - grow) & (X <= bx1 + grow) & (Y >= by0 - grow) & (Y <= by1 + grow)
        grid[m] = val

    for s in env.spaces:
        fill(*s["r"], 254)
    for cn in conns:                        # the entrance / exit side stays unknown outside
        pass
    for cx, cy, sx, sy in boxes:
        fill(cx - sx / 2, cy - sy / 2, cx + sx / 2, cy + sy / 2, 0, grow=RES / 2)
    for ob in env.obstacles:
        dx, dy = ob["dims"]
        fill(ob["x"] - dx / 2, ob["y"] - dy / 2, ob["x"] + dx / 2, ob["y"] + dy / 2, 0, grow=RES / 2)
    return grid, dict(resolution=RES, origin=[x0, y0], width=w, height=h)


def write_pgm(path, grid):
    img = grid[::-1]                        # PGM row 0 = top = highest y
    with open(path, "wb") as f:
        f.write(f"P5\n{img.shape[1]} {img.shape[0]}\n255\n".encode())
        f.write(img.tobytes())


# ------------------------------------------------------------------ main
def build(key, opacity=floor_labels.OPACITY):
    env = ENVS[key]()
    rules = yaml.safe_load((ROOT / "DeoNav-Data" / "knowledge" / "rules" / f"rules_{key}.yaml").read_text())
    name = f"deonav_{key}"
    boxes = wall_boxes(env)
    conns = connections(env)
    (PKG / "worlds").mkdir(exist_ok=True)
    (PKG / "maps").mkdir(exist_ok=True)
    (PKG / "layouts").mkdir(exist_ok=True)
    (PKG / "worlds" / f"env_{key}.sdf").write_text(world_sdf(env, name, boxes, conns))
    tg = {k: [round(a, 4), round(b, 4)] for k, (a, b) in targets(env).items()}
    floor, extra = floor_labels.build(env, key, conns, tg, FILL, PKG / "worlds", opacity)
    (PKG / "worlds" / f"env_{key}_labels.sdf").write_text(world_sdf(env, name, boxes, conns, floor, extra))
    xs = [v for s in env.spaces for v in (s["r"][0], s["r"][2])]
    ys = [v for s in env.spaces for v in (s["r"][1], s["r"][3])]
    gc = gui_config((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, max(xs) - min(xs), max(ys) - min(ys))
    if gc:
        (PKG / "worlds" / f"env_{key}.gui.config").write_text(gc)
        (PKG / "worlds" / f"env_{key}_labels.gui.config").write_text(
            gui_config((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, max(xs) - min(xs), max(ys) - min(ys), 1.1))
    grid, meta = rasterize(env, boxes, conns)
    write_pgm(PKG / "maps" / f"env_{key}.pgm", grid)
    (PKG / "maps" / f"env_{key}.yaml").write_text(yaml.safe_dump(dict(
        image=f"env_{key}.pgm", mode="trinary", resolution=RES, origin=[meta["origin"][0], meta["origin"][1], 0.0],
        negate=0, occupied_thresh=0.65, free_thresh=0.25), sort_keys=False))
    dyn = dyn_models(env, key, conns, rules.get("states") or {})
    x, y, side = env.entrance
    start = [x + 0.3 if side == "W" else x, y, 0.0 if side == "W" else math.pi]
    layout = dict(env=key, world=name, title=env.title, wall_thickness=T, wall_height=H,
                  spaces=[dict(id=s["id"], name=s["name"].replace("\n", " "), kind=s["kind"], r=list(s["r"]),
                               corridor=s["kind"] in CORR_KINDS) for s in env.spaces],
                  connections=conns, walls=boxes,
                  obstacles=[dict(o, height=OBST_H[o["category"]]) for o in env.obstacles],
                  dynamic=dyn, entrance=list(env.entrance), exit=list(env.exit), start=start, targets=tg,
                  map=meta, robot_name="deonav_robot")
    (PKG / "layouts" / f"env_{key}.json").write_text(json.dumps(layout, indent=1))
    print(f"{key}: {len(env.spaces)} spaces, {len(conns)} connections, {len(boxes)} wall boxes, "
          f"{len(env.obstacles)} obstacles, {len(dyn)} gates/blockable passages, map {meta['width']}x{meta['height']}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("envs", nargs="*", metavar="ENV", help="S, M and/or C (default: all three)")
    ap.add_argument("--opacity", type=float, default=floor_labels.OPACITY,
                    help="opacity of the floor colours of the labelled worlds (1.0 = the colours of the 2D plans)")
    a = ap.parse_args()
    for k in a.envs or ["S", "M", "C"]:
        if k not in ENVS:
            sys.exit(f"unknown environment {k}: S, M or C")
        build(k, a.opacity)
