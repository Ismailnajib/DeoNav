import json, sys, time, pathlib, math
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Patch
from matplotlib import font_manager as fm

sys.path.insert(0, str(pathlib.Path(__file__).parent))
from envs import ENVS, CORR_KINDS
import objects as OBJ
OBJECT_ENVS = set()        # no furniture in any environment

fm.fontManager.addfont("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf")
fm.fontManager.addfont("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf")
plt.rcParams["font.family"] = "DejaVu Sans"
OUT = pathlib.Path(__file__).resolve().parent / "out"
OUT.mkdir(exist_ok=True)

FILL = {"room": "#dbe6f5", "restricted": "#f7d9bd", "public": "#e3dcf6", "corridor": "#f1f1f1",
        "lobby": "#e3dcf6", "bridge": "#eef0f2", "aisle": "#eef0f2"}
RGB = {k: [int(v[i:i + 2], 16) / 255 for i in (1, 3, 5)] for k, v in FILL.items()}


def subtract(iv, cuts):
    out = [iv]
    for a, b in cuts:
        nxt = []
        for s, e in out:
            if b <= s or a >= e:
                nxt.append((s, e))
            else:
                if a > s:
                    nxt.append((s, a))
                if b < e:
                    nxt.append((b, e))
        out = nxt
    return [(s, e) for s, e in out if e - s > 1e-6]


# ---------------------------------------------------------------- 2D plan
def draw_plan(env, fs):
    doors, juncs = env.connections()
    W = max(s["r"][2] for s in env.spaces) - min(s["r"][0] for s in env.spaces)
    H = max(s["r"][3] for s in env.spaces) - min(s["r"][1] for s in env.spaces)
    scale = 0.42 if W > 60 else 0.55
    fig, ax = plt.subplots(figsize=(max(10, W * scale), max(6, H * scale + 2.2)), dpi=200)
    ax.set_aspect("equal")
    ax.axis("off")
    for s in env.spaces:
        x0, y0, x1, y1 = s["r"]
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=FILL[s["kind"]], ec="none", zorder=1))
    # walls
    for s in env.spaces:
        for side in "NSEW":
            o, c, a, b = env.edge(s["r"], side)
            cuts = []
            for d in doors + juncs:
                if d["o"] == o and abs(d["c"] - c) < 1e-6 and (d["a"] == s["id"] or d["b"] == s["id"]):
                    if "lo" in d and not d.get("label"):
                        cuts.append((d["lo"], d["hi"]))
                    else:
                        w = d["width"] if "lo" in d else 1.0
                        cuts.append((d["m"] - w / 2, d["m"] + w / 2))
            for pt in (env.entrance, env.exit):
                x, y, dr = pt
                if dr in ("W", "E") and o == "v" and abs(c - (s["r"][0] if dr == "W" else s["r"][2])) < 1e-6 \
                        and side == dr and s["r"][1] <= y <= s["r"][3]:
                    cuts.append((y - 0.9, y + 0.9))
            for p, q in subtract((a, b), cuts):
                if o == "h":
                    ax.plot([p, q], [c, c], color="#3b4252", lw=1.6, solid_capstyle="butt", zorder=3)
                else:
                    ax.plot([c, c], [p, q], color="#3b4252", lw=1.6, solid_capstyle="butt", zorder=3)
    # furniture and machines
    for ob in getattr(env, "objects", []):
        dx, dy = ob["dims"]
        ax.add_patch(Rectangle((ob["x"] - dx / 2, ob["y"] - dy / 2), dx, dy, fc="#7b8794", ec="#3e4c59",
                               lw=0.4, zorder=2.5))
    # corridor obstacles (narrowing)
    for ob in getattr(env, "obstacles", []):
        dx, dy = ob["dims"]
        ax.add_patch(Rectangle((ob["x"] - dx / 2, ob["y"] - dy / 2), dx, dy, fc="#dd6b20", ec="#9c4221",
                               lw=0.6, zorder=2.6))
        ax.text(ob["x"], ob["y"], ob["id"], ha="center", va="center", fontsize=fs * 0.62, color="white",
                fontweight="bold", zorder=2.7)
    # door markers
    for d in doors:
        w = 1.0
        if d["o"] == "h":
            ax.add_patch(Rectangle((d["m"] - w / 2, d["c"] - 0.12), w, 0.24, fc="#1f2329", zorder=4))
        else:
            ax.add_patch(Rectangle((d["c"] - 0.12, d["m"] - w / 2), 0.24, w, fc="#1f2329", zorder=4))
    for j in juncs:
        if j.get("label"):
            w = j["width"]
            blk = j.get("blockable")
            col = "#dd6b20" if blk else "#c53030"
            kw = dict(fc="#fbd38d", ec=col, lw=1.2, ls="--", hatch="////", zorder=4) if blk else \
                dict(fc="none", ec=col, lw=1.2, ls="--", zorder=4)
            th = 0.5 if blk else 0.28
            if j["o"] == "h":
                ax.add_patch(Rectangle((j["m"] - w / 2, j["c"] - th / 2), w, th, **kw))
                tx, ty = j["m"] + w / 2 + 0.4, j["c"] - 0.9
            else:
                ax.add_patch(Rectangle((j["c"] - th / 2, j["m"] - w / 2), th, w, **kw))
                tx, ty = j["c"] + 0.4, j["m"] + w / 2 + 0.2
            ax.text(tx, ty, j["label"], fontsize=fs * 0.9, color=col, zorder=6, fontweight="bold",
                    ha="left", bbox=dict(fc="white", ec="none", alpha=0.75, pad=0.3))
    # labels
    seen = set()
    for s in env.spaces:
        x0, y0, x1, y1 = s["r"]
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        if s["kind"] in CORR_KINDS and s["kind"] not in ("lobby",):
            if s["name"] in seen:
                continue
            seen.add(s["name"])
            rot = 90 if (y1 - y0) > (x1 - x0) * 1.5 else 0
            ax.text(cx, cy, s["name"], ha="center", va="center", fontsize=fs * 0.85, color="#52606d",
                    style="italic", rotation=rot, zorder=5)
        else:
            lab = s["name"] if s["kind"] == "lobby" else f"{s['id']}\n{s['name']}"
            ax.text(cx, cy, lab, ha="center", va="center", fontsize=fs, color="#1f2933", zorder=5,
                    linespacing=1.1, fontweight="normal",
                    bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="none", alpha=0.8))
    # entrance / exit
    for pt, txt, col, sgn in ((env.entrance, "Entrance", "#2f855a", 1), (env.exit, "Exit", "#c53030", 1)):
        x, y, dr = pt
        if dr == "W":
            ax.annotate("", xy=(x + 0.4, y), xytext=(x - 3.0, y), arrowprops=dict(arrowstyle="-|>", color=col,
                                                                                lw=2), zorder=7)
            ax.text(x - 3.2, y, txt, ha="right", va="center", fontsize=fs * 1.15, color=col, fontweight="bold")
        else:
            ax.annotate("", xy=(x + 3.0, y), xytext=(x - 0.4, y), arrowprops=dict(arrowstyle="-|>", color=col,
                                                                                lw=2), zorder=7)
            ax.text(x + 3.2, y, txt, ha="left", va="center", fontsize=fs * 1.15, color=col, fontweight="bold")
    xs = [s["r"][0] for s in env.spaces] + [s["r"][2] for s in env.spaces]
    ys = [s["r"][1] for s in env.spaces] + [s["r"][3] for s in env.spaces]
    ax.set_xlim(min(xs) - 6, max(xs) + 6)
    ax.set_ylim(min(ys) - 3.5, max(ys) + 3.6)
    ax.text(min(xs) - 5, max(ys) + 2.6, env.title, fontsize=max(fs * 2.1, 0.22 * W), fontweight="bold",
            color="#102a43")
    ax.text(min(xs) - 5, max(ys) + 1.2, env.subtitle, fontsize=max(fs * 1.1, 0.115 * W), color="#52606d")
    handles = [Patch(fc=FILL["room"], ec="#8a93a0", label="Room"),
               Patch(fc=FILL["restricted"], ec="#8a93a0", label="Restricted room"),
               Patch(fc=FILL["public"], ec="#8a93a0", label="Public space"),
               Patch(fc=FILL["corridor"], ec="#8a93a0", label="Corridor"),
               Patch(fc="#1f2329", label="Door"), Patch(fc="none", ec="#c53030", ls="--", label="Gate (open in the map; open/closed state comes from the ontology)")]
    if getattr(env, "objects", None):
        handles.append(Patch(fc="#7b8794", ec="#3e4c59", label="Furniture / machine"))
    if getattr(env, "obstacles", None):
        handles.append(Patch(fc="#dd6b20", ec="#9c4221", label="Obstacle (narrows, still passable)"))
    if getattr(env, "blockable", None):
        handles.append(Patch(fc="#fbd38d", ec="#dd6b20", hatch="////", ls="--", label="May be blocked (state from LiDAR)"))
    ax.legend(handles=handles, loc="lower center", bbox_to_anchor=(0.5, -0.04), ncol=len(handles), frameon=False,
              fontsize=max(8, fs * 1.05))
    path = OUT / f"env_{env.key}_2d.png"
    fig.savefig(path, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    return path


# ---------------------------------------------------------------- PyRoboSim
def build_pyrobosim(env, inset=0.3, wall=0.15):
    from pyrobosim.core import World
    doors, juncs = env.connections()
    w = World()
    w.set_metadata(locations=OBJ.write_metadata(OUT / "location_metadata.yaml"))
    for s in env.spaces:
        x0, y0, x1, y1 = s["r"]
        fp = [(x0 + inset, y0 + inset), (x1 - inset, y0 + inset), (x1 - inset, y1 - inset), (x0 + inset, y1 - inset)]
        r = w.add_room(name=s["id"], footprint=fp, color=RGB[s["kind"]], wall_width=wall)
        if r is None:
            raise RuntimeError(f"room {s['id']} rejected")
    sp = {s["id"]: s for s in env.spaces}
    halls = {}
    for d in doors + juncs:
        ra, rb = sp[d["a"]]["r"], sp[d["b"]]["r"]

        def depth(r, o):
            return (r[3] - r[1]) if o == "h" else (r[2] - r[0])

        da = min(1.0, depth(ra, d["o"]) / 2 - 0.05)
        db = min(1.0, depth(rb, d["o"]) / 2 - 0.05)
        # side tells where b lies relative to a
        sgn = 1 if d["side"] in ("N", "E") else -1
        if d["o"] == "h":
            pts = [(d["m"], d["c"] - sgn * da), (d["m"], d["c"] + sgn * db)]
        else:
            pts = [(d["c"] - sgn * da, d["m"]), (d["c"] + sgn * db, d["m"])]
        h = w.add_hallway(name=d["id"], room_start=d["a"], room_end=d["b"], width=d["width"],
                          conn_method="points", conn_points=pts, wall_width=wall)
        if h is None:
            raise RuntimeError(f"hallway {d['id']} rejected")
        halls[d["id"]] = h
    from pyrobosim.utils.pose import Pose
    rejected = []
    for ob in getattr(env, "objects", []):
        loc = w.add_location(name=ob["id"], category=ob["category"], parent=ob["room"],
                             pose=Pose(x=ob["x"], y=ob["y"]))
        if loc is None:
            rejected.append(ob["id"])
    for ob in getattr(env, "obstacles", []):
        loc = w.add_location(name=ob["id"], category=ob["category"], parent=ob["corridor"],
                             pose=Pose(x=ob["x"], y=ob["y"], yaw=0.0 if ob["dims"][0] >= ob["dims"][1] else 1.5708))
        if loc is None:
            raise RuntimeError(f"obstacle {ob['id']} rejected")
    if rejected:
        print("objects rejected:", rejected)
    env.objects = [o for o in getattr(env, "objects", []) if o["id"] not in rejected]
    return w, halls


def targets(env):
    doors, _ = env.connections()
    out = {}
    for s in env.spaces:
        x0, y0, x1, y1 = s["r"]
        if s["kind"] in CORR_KINDS:
            out[s["id"]] = ((x0 + x1) / 2, (y0 + y1) / 2)
            continue
        d = next((d for d in doors if d["a"] == s["id"]), None)
        if d is None:
            d = next(d for d in doors if d["b"] == s["id"])
            inward = {"N": "S", "S": "N", "E": "W", "W": "E"}[d["side"]]
        else:
            inward = {"N": "S", "S": "N", "E": "W", "W": "E"}[d["side"]]
        px, py = (d["m"], d["c"]) if d["o"] == "h" else (d["c"], d["m"])
        off = {"N": (0, 0.9), "S": (0, -0.9), "E": (0.9, 0), "W": (-0.9, 0)}[inward]
        out[s["id"]] = (px + off[0], py + off[1])
    return out


def validate(env, w, halls, res=0.1):
    from pyrobosim.core import Robot
    from pyrobosim.utils.pose import Pose
    from pyrobosim.navigation import AStarPlanner
    rob = Robot(name="robot", radius=0.18,
                path_planner=AStarPlanner(grid_resolution=res, grid_inflation_radius=0.2))
    x, y, _ = env.entrance
    w.add_robot(rob, pose=Pose(x=x + 0.3 if env.entrance[2] == "W" else x, y=y))
    ok, fail, t0 = 0, [], time.time()
    tg = targets(env)
    for s in env.spaces:
        cx, cy = tg[s["id"]]
        p = rob.path_planner.plan(rob.get_pose(), Pose(x=cx, y=cy))
        if p is not None and p.num_poses > 0:
            ok += 1
        else:
            fail.append(s["id"])
    report = dict(environment=env.key, spaces=len(env.spaces), objects=len(getattr(env, "objects", [])),
                  reachable=ok, unreachable=fail,
                  seconds=round(time.time() - t0, 1))
    ex = env.exit
    p = rob.path_planner.plan(rob.get_pose(), Pose(x=ex[0] - 0.3, y=ex[1]))
    report["entrance_to_exit_m"] = round(p.length, 1) if p and p.num_poses else None
    for jid, h in halls.items():
        if jid in env.special or jid in getattr(env, "blockable", {}):
            w.close_location(h)
            rob.path_planner.reset()
            p2 = rob.path_planner.plan(rob.get_pose(), Pose(x=ex[0] - 0.3, y=ex[1]))
            report[f"entrance_to_exit_with_{jid}_closed_m"] = round(p2.length, 1) if p2 and p2.num_poses else None
            cut = []
            for s2 in env.spaces:
                cx, cy = tg[s2["id"]]
                p3 = rob.path_planner.plan(rob.get_pose(), Pose(x=cx, y=cy))
                if not (p3 is not None and p3.num_poses > 0):
                    cut.append(s2["id"])
            report[f"unreachable_with_{jid}_closed"] = cut
            w.open_location(h)
            rob.path_planner.reset()
    return report


if __name__ == "__main__":
    keys = sys.argv[1:] or ["S", "M", "C"]
    fs = {"S": 8, "M": 7, "C": 5.2}
    reports = []
    for k in keys:
        env = ENVS[k]()
        env.objects = OBJ.place(env) if k in OBJECT_ENVS else []
        w, halls = build_pyrobosim(env)
        print(k, "plan ->", draw_plan(env, fs[k]))
        topo = env.to_json()
        topo["objects"] = env.objects
        (OUT / f"env_{k}_topology.json").write_text(json.dumps(topo, indent=2))
        from pyrobosim.core import WorldYamlWriter
        yp = OUT / f"env_{k}_pyrobosim.yaml"
        WorldYamlWriter().to_file(w, yp)
        yp.write_text(yp.read_text().replace(str(OUT / "location_metadata.yaml"), "$PWD/location_metadata.yaml"))
        rep = validate(env, w, halls)
        print(rep)
        reports.append(rep)
    (OUT / f"validation_{'_'.join(keys)}.json").write_text(json.dumps(reports, indent=2))
