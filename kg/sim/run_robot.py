"""Move a simulated LiDAR robot from the entrance to a goal, following the DeoNav certified route.

    python3 run_robot.py C --role TrainedOperator --goal F-02 --time 12:30
    python3 run_robot.py S --role Staff --goal S-04 --avoid CM --state fd1=closed
    python3 run_robot.py M --role Visitor --goal M-24 --time 07:30

Steps
 1. DeoNav arbiter (kg/query.py): is the goal permitted?  which spaces and gates may be used?
 2. PyRoboSim world (env2d/build.py): every door / junction NOT on the certified route is closed,
    so the robot physically cannot leave the permitted route.
 3. A* on the occupancy grid (0.1 m) from the entrance to the goal, then PyRoboSim executes the path.
    Speed obligations of the arbiter (e.g. 0.3 m/s in the factory aisles) are applied per space.
 4. Output: an animation (GIF + MP4) with the robot, its trail and its 2D LiDAR rays, and a JSON log.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
KG = HERE.parent
ENV2D = KG.parent / "env2d"
sys.path.insert(0, str(KG))
sys.path.insert(0, str(ENV2D))
OUT = HERE / "out"
OUT.mkdir(exist_ok=True)

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import animation
from matplotlib.patches import Circle, Rectangle

import build as B          # env2d/build.py  (PyRoboSim world builder)
import envs as E           # env2d/envs.py   (environment definitions)
from query import World    # kg/query.py     (DeoNav arbiter + certified route)

ROBOT_RADIUS, NOMINAL_SPEED = 0.18, 0.8          # m, m/s
FILL = {"room": "#dbe7f5", "restricted": "#f8dcc0", "public": "#e4dcf6", "corridor": "#eef0f3",
        "lobby": "#e4dcf6", "bridge": "#eef0f3", "aisle": "#eef0f3"}


def arbitrate(args):
    w = World(args.env)
    states = dict(s.split("=") for s in args.state)
    res = w.query(args.role, args.goal, args.time, args.day, states, args.avoid)
    return w, res


def build_world(env):
    from pyrobosim.navigation import AStarPlanner
    from pyrobosim.navigation.execution import ConstantVelocityExecutor
    from pyrobosim.core import Robot
    from pyrobosim.sensors.lidar import Lidar2D
    from pyrobosim.utils.pose import Pose
    world, halls = B.build_pyrobosim(env)
    lidar = Lidar2D(update_rate_s=0.1, angle_units="degrees", min_angle=-120, max_angle=120,
                    angular_resolution=4.0, max_range_m=6.0)
    robot = Robot(name="robot", radius=ROBOT_RADIUS,
                  path_planner=AStarPlanner(grid_resolution=0.1, grid_inflation_radius=0.2),
                  path_executor=ConstantVelocityExecutor(dt=0.1, linear_velocity=NOMINAL_SPEED),
                  sensors={"lidar": lidar}, start_sensor_threads=False)
    x, y, side = env.entrance
    world.add_robot(robot, pose=Pose(x=x + 0.3 if side == "W" else x, y=y))
    return world, halls, robot, lidar


def space_at(env, x, y):
    for s in env.spaces:
        x0, y0, x1, y1 = s["r"]
        if x0 <= x <= x1 and y0 <= y <= y1:
            return s["id"]
    return None


def speed_profile(env, poses, obligations):
    """Time stamp of every pose, using the arbiter's speed limits per space."""
    limit = {}
    for o in obligations:
        if o["action"] == "speed_limit":
            for sid in o["spaces"]:
                limit[sid] = min(limit.get(sid, 9), o["value"])
    t, out = 0.0, [0.0]
    for (x0, y0), (x1, y1) in zip(poses, poses[1:]):
        sid = space_at(env, (x0 + x1) / 2, (y0 + y1) / 2)
        v = min(NOMINAL_SPEED, limit.get(sid, NOMINAL_SPEED))
        t += math.hypot(x1 - x0, y1 - y0) / v
        out.append(t)
    return out, limit


def densify(poses, step=0.1):
    pts = [poses[0]]
    for (x0, y0), (x1, y1) in zip(poses, poses[1:]):
        n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
        for k in range(1, n + 1):
            pts.append((x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n))
    return pts


def draw_static(ax, env, route_spaces, closed_ids):
    doors, juncs = env.connections()
    for s in env.spaces:
        x0, y0, x1, y1 = s["r"]
        on = s["id"] in route_spaces
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=FILL[s["kind"]], ec="#3b4252", lw=0.6,
                               alpha=1.0 if on else 0.45, zorder=1))
        if s["kind"] not in B.CORR_KINDS:
            ax.text((x0 + x1) / 2, (y0 + y1) / 2, s["id"], ha="center", va="center", fontsize=5.5,
                    color="#1f2933" if on else "#8a93a0", zorder=2)
    for d in doors + juncs:
        w = d.get("width", 1.0)
        closed = d["id"] in closed_ids
        col = "#9aa5b1" if closed else "#2f855a"
        if d["o"] == "h":
            ax.add_patch(Rectangle((d["m"] - w / 2, d["c"] - 0.12), w, 0.24, fc=col, ec="none", zorder=3))
        else:
            ax.add_patch(Rectangle((d["c"] - 0.12, d["m"] - w / 2), 0.24, w, fc=col, ec="none", zorder=3))
    for ob in getattr(env, "obstacles", []):
        dx, dy = ob["dims"]
        ax.add_patch(Rectangle((ob["x"] - dx / 2, ob["y"] - dy / 2), dx, dy, fc="#dd6b20", ec="#9c4221",
                               lw=0.5, zorder=3))
    xs = [v for s in env.spaces for v in (s["r"][0], s["r"][2])]
    ys = [v for s in env.spaces for v in (s["r"][1], s["r"][3])]
    ax.set_xlim(min(xs) - 1, max(xs) + 1)
    ax.set_ylim(min(ys) - 1, max(ys) + 1)
    ax.set_aspect("equal")
    ax.axis("off")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("env", choices=["S", "M", "C"])
    ap.add_argument("--role", required=True)
    ap.add_argument("--goal", required=True)
    ap.add_argument("--time", default="10:00")
    ap.add_argument("--day", default="Tue")
    ap.add_argument("--avoid", nargs="*", default=[])
    ap.add_argument("--state", nargs="*", default=[], help="var=value")
    ap.add_argument("--fps", type=int, default=12)
    ap.add_argument("--speedup", type=float, default=8.0, help="simulated seconds per video second")
    a = ap.parse_args()
    tag = f"{a.env}_{a.goal}_{a.role}_{a.time.replace(':', '')}"

    # 1. arbiter -------------------------------------------------------------
    kgw, res = arbitrate(a)
    log = dict(request=vars(a), status=res["status"], explanation=res["explanation"])
    print(f"[arbiter] {res['status']}")
    for line in res["explanation"]:
        print("   ", line)
    env = E.ENVS[a.env]()
    if res["status"] not in ("ok", "relaxed", "evacuate"):
        fig, ax = plt.subplots(figsize=(12, 6), dpi=130)
        draw_static(ax, env, set(), set())
        ax.set_title(f"{a.role} -> {a.goal} at {a.day} {a.time}: {res['status'].upper()}\n" +
                     "\n".join(res["explanation"][:3]), fontsize=8, loc="left")
        fig.savefig(OUT / f"{tag}.png", bbox_inches="tight")
        (OUT / f"{tag}.json").write_text(json.dumps(log, indent=2))
        print(f"no motion; picture and log in {OUT}")
        return

    route = res["route"]
    goal = res.get("goal") if res["status"] != "evacuate" else route[-1]
    route_spaces = {n for n in route if n in kgw.spaces}
    route_conns = {n for n in route if n not in kgw.spaces}

    # 2. PyRoboSim world, everything off the certified route closed -----------
    world, halls, robot, lidar = build_world(env)
    closed = [hid for hid in halls if hid not in route_conns]
    for hid in closed:
        world.close_location(halls[hid])
    robot.reset_path_planner()

    # 3. A* to the goal entry point, then execution ---------------------------
    from pyrobosim.utils.pose import Pose
    tx, ty = B.targets(env)[route[-1]]
    t0 = time.time()
    path = robot.plan_path(goal=Pose(x=tx, y=ty))
    if path is None or path.num_poses == 0:
        print("A* found no path inside the certified route")
        log["error"] = "no metric path"
        (OUT / f"{tag}.json").write_text(json.dumps(log, indent=2))
        return
    plan_s = time.time() - t0
    result = robot.follow_path(path, realtime_factor=1000.0)
    poses = [(p.x, p.y) for p in path.poses]
    dense = densify(poses)
    stamps, limits = speed_profile(env, dense, res.get("obligations", []))
    print(f"[A*] {path.length:.1f} m, planned in {plan_s:.2f} s; execution: {result.status.name}")
    print(f"[motion] {stamps[-1]:.0f} s at up to {NOMINAL_SPEED} m/s, speed limits {limits or 'none'}")

    # LiDAR scans along the way (the robot only perceives with its 2D LiDAR)
    angles = [math.radians(-120 + 4 * k) for k in range(int(240 / 4) + 1)]

    def scan_at(i):
        x, y = dense[i]
        j = min(i + 3, len(dense) - 1)
        yaw = math.atan2(dense[j][1] - y, dense[j][0] - x) if j > i else 0.0
        robot.set_pose(Pose(x=x, y=y, yaw=yaw))
        lidar.update()
        rng = lidar.get_measurement()
        return x, y, yaw, list(rng) if rng is not None else []

    # 4. animation -------------------------------------------------------------
    sim_dt = a.speedup / a.fps
    frames, k, tt = [], 0, 0.0
    while tt <= stamps[-1] + 1e-6:
        while k < len(stamps) - 1 and stamps[k + 1] < tt:
            k += 1
        frames.append(k)
        tt += sim_dt
    frames.append(len(dense) - 1)

    W = max(s["r"][2] for s in env.spaces) - min(s["r"][0] for s in env.spaces)
    fig, ax = plt.subplots(figsize=(min(18, max(9, W * 0.22)), 7), dpi=110)
    draw_static(ax, env, route_spaces, set(closed))
    ax.plot([p[0] for p in poses], [p[1] for p in poses], color="#2b6cb0", lw=0.8, ls="--", alpha=0.5, zorder=4)
    trail, = ax.plot([], [], color="#2b6cb0", lw=2.0, zorder=5)
    rays = [ax.plot([], [], color="#e53e3e", lw=0.35, alpha=0.6, zorder=4)[0] for _ in angles]
    body = Circle(dense[0], ROBOT_RADIUS * 2.2, fc="#6b46c1", ec="white", lw=1.0, zorder=6)
    ax.add_patch(body)
    head, = ax.plot([], [], color="white", lw=1.4, zorder=7)
    title = ax.set_title("", fontsize=9, loc="left")
    gates = ", ".join(res.get("gates_used", [])) or "none"
    obl = "; ".join(f"{o['norm']} {o['action']}" + (f" {o['value']} m/s" if o.get('value') else "")
                    for o in res.get("obligations", [])) or "none"

    def update(fi):
        i = frames[fi]
        x, y, yaw, rng = scan_at(i)
        trail.set_data([p[0] for p in dense[:i + 1]], [p[1] for p in dense[:i + 1]])
        body.center = (x, y)
        head.set_data([x, x + 0.6 * math.cos(yaw)], [y, y + 0.6 * math.sin(yaw)])
        for r_line, ang, r in zip(rays, angles, rng if rng else [0] * len(angles)):
            r = min(float(r), 6.0) if r == r else 6.0
            r_line.set_data([x, x + r * math.cos(yaw + ang)], [y, y + r * math.sin(yaw + ang)])
        sid = space_at(env, x, y) or "-"
        title.set_text(f"DeoNav | {a.role} -> {goal} | {a.day} {a.time} | status {res['status']} | "
                       f"t = {stamps[i]:5.1f} s | in {sid} | route {res['length_m']} m | gates: {gates}\n"
                       f"obligations: {obl}")
        return [trail, body, head, title] + rays

    anim = animation.FuncAnimation(fig, update, frames=len(frames), interval=1000 / a.fps, blit=False)
    gif, mp4 = OUT / f"{tag}.gif", OUT / f"{tag}.mp4"
    anim.save(gif, writer=animation.PillowWriter(fps=a.fps))
    try:
        anim.save(mp4, writer=animation.FFMpegWriter(fps=a.fps, codec="libx264",
                                                     extra_args=["-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p",
                                                                 "-vf", "scale=trunc(iw/2)*2:trunc(ih/2)*2"]))
    except Exception as ex:
        mp4 = None
        print("mp4 skipped:", str(ex)[:120])
    plt.close(fig)
    log.update(route=route, gates_used=res.get("gates_used"), obligations=res.get("obligations"),
               closed_connections=closed, metric_path_m=round(path.length, 2), planning_s=round(plan_s, 3),
               travel_time_s=round(stamps[-1], 1), execution=result.status.name,
               waypoints=res.get("waypoints"))
    (OUT / f"{tag}.json").write_text(json.dumps(log, indent=2))
    print(f"animation: {gif.name}" + (f", {mp4.name}" if mp4 else "") + f"; log: {tag}.json  (in {OUT})")


if __name__ == "__main__":
    main()
