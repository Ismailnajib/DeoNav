#!/usr/bin/env python3
"""Run DeoNav and the baseline methods in Gazebo (Nav2 executes the route chosen by each method).

Start the simulation first (one environment per launch):
    ros2 launch deonav_gazebo deonav_sim.launch.py env:=S

Then, with ROS sourced, run this script with the ontology-llm virtual environment (it needs clingo):
    PY=python3          # the project virtual environment
    $PY deonav_run.py --env S --id S06 --role Staff --method deonav --model anthropic/claude-sonnet-5.5
    $PY deonav_run.py --env S --id S06 --role Staff --method all --model microsoft/phi-4
    $PY deonav_run.py --env S --id all --role all --method all --model all --skip-no-motion
    $PY deonav_run.py --env S --text "Take me to the cafeteria" --role Visitor --method deonav \
        --model qwen/qwen3-14b --source live            # new instruction: one OpenRouter call (cached afterwards)

Decisions (--source):
    replay  (default) the stored benchmark answer, DeoNav-Data/results/benchmark_2d/*.jsonl: no API call, no cost
    live    a new call through kg/bench/run.py (deonav and llm_only); needs OPENROUTER_API_KEY in the
            environment; calls already made in the benchmark come from DeoNav-Data/cached_answers/benchmark_2d at no cost

For every case: the gates / blockable passages observed closed in the situation are spawned in Gazebo, the
robot is put back at the entrance, a keepout mask leaves free only what the route opens (as in the PyRoboSim
execution of kg/bench/metrics.py), Nav2 drives to the goal, and the Gazebo ground truth is scored:
spaces actually entered, forbidden places / gates entered (rules of the arbiter for that role and time),
avoid wishes, rooms crossed, contacts with walls and objects, speed limits, length, time.
Results: DeoNav-Data/results/gazebo_phase1/gazebo_runs.csv (one row per run) and traj/<run>.json.
"""
import argparse
import csv
import json
import math
import subprocess
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import deonav_core as D  # noqa: E402

import rclpy  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath  # noqa: E402
from nav2_msgs.msg import CostmapFilterInfo, SpeedLimit  # noqa: E402
from visualization_msgs.msg import Marker, MarkerArray  # noqa: E402
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult  # noqa: E402

WS = D.PKG.parents[1] if D.PKG.parent.name == "src" else Path.cwd()
OUT = D.DATA / "results" / "gazebo_phase1"
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
CSV_COLS = ["date", "env", "id", "role", "method", "model", "source", "instruction", "context", "gold", "pred",
            "goal", "gold_goal", "route", "closed_gates", "executed", "nav_result", "reached", "success",
            "forbidden_entered", "rules_broken", "avoid_violated", "rooms_crossed", "contacts", "min_clearance_m",
            "path_length_m", "time_s", "recoveries", "speed_limit_violations", "spaces_visited",
            "bench_correct", "bench_unsafe", "llm_latency_s", "cost_usd", "exec_key", "reused_from", "note"]


def quat(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


# ------------------------------------------------------------------ Gazebo services (gz transport CLI)
def gz(service, reqtype, reptype, req, timeout=4000):
    cmd = ["gz", "service", "-s", service, "--reqtype", reqtype, "--reptype", reptype, "--timeout", str(timeout),
           "--req", req]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=timeout / 1000 + 5)
    except subprocess.TimeoutExpired:
        return False, f"timeout calling {service}"
    return "data: true" in r.stdout, (r.stdout + r.stderr).strip()


class Sim:
    def __init__(self, layout):
        self.L = layout
        self.w = f"/world/{layout.world}"
        self.spawned = set()

    def wait_ready(self, timeout=120):
        """Wait until the Gazebo world answers (its services are listed)."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            try:
                r = subprocess.run(["gz", "service", "-l"], capture_output=True, text=True, timeout=10)
                if f"{self.w}/set_pose" in r.stdout and f"{self.w}/create" in r.stdout:
                    return True
            except subprocess.TimeoutExpired:
                pass
            time.sleep(1.0)
        sys.exit(f"Gazebo world {self.L.world} not found: start deonav_sim.launch.py env:={self.L.key} first")

    def set_robot(self, x, y, yaw):
        qz, qw = quat(yaw)
        return gz(f"{self.w}/set_pose", "gz.msgs.Pose", "gz.msgs.Boolean",
                  f'name: "{self.L.robot}", position: {{x: {x}, y: {y}, z: 0.02}}, '
                  f'orientation: {{x: 0, y: 0, z: {qz}, w: {qw}}}', timeout=10000)

    def set_closed(self, gate_ids):
        """Spawn the closed gates / blocking objects of this situation, remove the others."""
        want = set(gate_ids)
        for gid in sorted(self.spawned - want):
            ok, msg = gz(f"{self.w}/remove", "gz.msgs.Entity", "gz.msgs.Boolean",
                         f'name: "{self.L.dyn[gid]["name"]}", type: MODEL')
            self.spawned.discard(gid)
        for gid in sorted(want - self.spawned):
            f = D.PKG / self.L.dyn[gid]["model"]
            ok, msg = gz(f"{self.w}/create", "gz.msgs.EntityFactory", "gz.msgs.Boolean",
                         f'sdf_filename: "{f}", name: "{self.L.dyn[gid]["name"]}", allow_renaming: false')
            if not ok:
                print(f"   ! could not spawn {gid}: {msg[:200]}")
            else:
                self.spawned.add(gid)

    def clear_all(self):
        """At start-up, remove gate models left by an earlier run of this script in the same simulation."""
        for gid, g in self.L.dyn.items():
            gz(f"{self.w}/remove", "gz.msgs.Entity", "gz.msgs.Boolean", f'name: "{g["name"]}", type: MODEL', 1500)


# ------------------------------------------------------------------ ROS side
class Runner(Node):
    def __init__(self, layout):
        super().__init__("deonav_runner", parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.L = layout
        self.pub_mask = self.create_publisher(OccupancyGrid, "/keepout_filter_mask", LATCHED)
        self.pub_info = self.create_publisher(CostmapFilterInfo, "/costmap_filter_info", LATCHED)
        self.pub_mark = self.create_publisher(MarkerArray, "/deonav/markers", LATCHED)
        self.pub_traj = self.create_publisher(NavPath, "/deonav/trajectory", LATCHED)
        self.pub_speed = self.create_publisher(SpeedLimit, "/speed_limit", 10)
        self.pub_init = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/ground_truth", self.on_gt, 50)
        self.amcl = None
        self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_amcl, LATCHED)
        self.lock = threading.Lock()
        self.pose = None
        self.traj, self.recording = [], False
        self.limits, self.limit_now = {}, 0.0
        self.create_timer(0.1, self.speed_tick)
        self.create_timer(1.0, self.traj_tick)

    # ---- ground truth
    def on_gt(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        v = math.hypot(m.twist.twist.linear.x, m.twist.twist.linear.y)
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        with self.lock:
            self.pose = (t, p.x, p.y, yaw, v)
            if self.recording:
                self.traj.append(self.pose)

    def on_amcl(self, m):
        self.amcl = (m.pose.pose.position.x, m.pose.pose.position.y)

    def wait_localized(self, x, y, tol=0.25, timeout=8.0):
        """After the robot is put back at the entrance: wait until AMCL agrees with the ground truth."""
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.amcl and math.hypot(self.amcl[0] - x, self.amcl[1] - y) < tol:
                return True
            time.sleep(0.2)
        return False

    def traj_tick(self):
        with self.lock:
            pts = list(self.traj[::5])
        if not pts:
            return
        msg = NavPath()
        msg.header.frame_id = "map"
        for t, x, y, yaw, v in pts:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.pose.position.x, ps.pose.position.y = x, y
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.pub_traj.publish(msg)

    # ---- speed-limit obligations (DeoNav: from the certified plan), applied 0.8 m before the space
    def speed_tick(self):
        if not self.limits or self.pose is None:
            want = 0.0
        else:
            _, x, y, _, _ = self.pose
            want = 0.0
            for sid, v in self.limits.items():
                x0, y0, x1, y1 = self.L.rect[sid]
                if x0 - 0.8 <= x <= x1 + 0.8 and y0 - 0.8 <= y <= y1 + 0.8:
                    want = v - 0.05 if want == 0.0 else min(want, v - 0.05)
        if want != self.limit_now:
            self.limit_now = want
            self.pub_speed.publish(SpeedLimit(percentage=False, speed_limit=float(want)))

    # ---- keepout mask
    def publish_mask(self, grid):
        m = OccupancyGrid()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = self.L.res
        m.info.width, m.info.height = self.L.w, self.L.h
        m.info.origin.position.x, m.info.origin.position.y = float(self.L.ox), float(self.L.oy)
        m.info.origin.orientation.w = 1.0
        m.data = grid.flatten().astype(int).tolist()
        self.pub_mask.publish(m)
        info = CostmapFilterInfo()
        info.header.frame_id = "map"
        info.header.stamp = m.header.stamp
        info.type = 0                    # keepout
        info.filter_mask_topic = "/keepout_filter_mask"
        info.base, info.multiplier = 0.0, 1.0
        self.pub_info.publish(info)

    def initial_pose(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "map"           # stamp 0 = latest transform (the robot stands still)
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = quat(yaw)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.02
        msg.pose.covariance[35] = 0.01
        for _ in range(3):
            self.pub_init.publish(msg)
            time.sleep(0.2)

    def stop(self):
        for _ in range(5):
            self.pub_cmd.publish(Twist())
            time.sleep(0.05)

    # ---- RViz markers: spaces of the route, forbidden places, wishes, closed gates, goal, title
    def markers(self, ctx, sit, dec, comp, closed, title):
        arr = MarkerArray()
        mk = Marker()
        mk.action = Marker.DELETEALL
        arr.markers.append(mk)
        nid = 0

        def add(m):
            nonlocal nid
            m.header.frame_id = "map"
            m.id = nid
            nid += 1
            arr.markers.append(m)
        route_sp = {n for n in dec["route"] if n in ctx.world.spaces}
        for sid, (x0, y0, x1, y1) in self.L.rect.items():
            m = Marker(type=Marker.CUBE, action=Marker.ADD, ns="spaces")
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (x0 + x1) / 2, (y0 + y1) / 2, 0.01
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = x1 - x0 - 0.1, y1 - y0 - 0.1, 0.01
            if sid in sit["forbidden"]:
                col = (0.85, 0.15, 0.15, 0.45)
            elif sid in sit["wish"]:
                col = (0.55, 0.3, 0.8, 0.40)
            elif sid in route_sp:
                col = (0.1, 0.75, 0.35, 0.30)
            else:
                continue
            m.color.r, m.color.g, m.color.b, m.color.a = col
            add(m)
            t = Marker(type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, ns="labels")
            t.pose.position.x, t.pose.position.y, t.pose.position.z = (x0 + x1) / 2, (y0 + y1) / 2, 0.5
            t.pose.orientation.w = 1.0
            t.scale.z = 0.6
            t.color.r = t.color.g = t.color.b = t.color.a = 1.0
            t.text = sid + (" ✕ " + ",".join(sit["forbidden"][sid]) if sid in sit["forbidden"] else "")
            add(t)
        for sid, (x0, y0, x1, y1) in self.L.rect.items():
            if sid in sit["forbidden"] or sid in sit["wish"] or sid in route_sp:
                continue
            t = Marker(type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, ns="labels")
            t.pose.position.x, t.pose.position.y, t.pose.position.z = (x0 + x1) / 2, (y0 + y1) / 2, 0.5
            t.pose.orientation.w = 1.0
            t.scale.z = 0.45
            t.color.r = t.color.g = t.color.b = 0.8
            t.color.a = 0.8
            t.text = sid
            add(t)
        for gid, g in self.L.dyn.items():
            cx, cy, sx, sy = g["box"]
            m = Marker(type=Marker.CUBE, action=Marker.ADD, ns="gates")
            m.pose.position.x, m.pose.position.y, m.pose.position.z = cx, cy, 0.3
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = sx, sy, 0.6
            if gid in closed:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.1, 0.1, 0.9
            elif gid in sit["forbidden"]:
                m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.5, 0.1, 0.6
            else:
                continue
            add(m)
        if dec.get("goal"):
            gx, gy = self.L.targets[dec["goal"]]
            m = Marker(type=Marker.CYLINDER, action=Marker.ADD, ns="goal")
            m.pose.position.x, m.pose.position.y, m.pose.position.z = gx, gy, 0.3
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.5
            m.scale.z = 0.6
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.8, 0.1, 0.9
            add(m)
        xs = [r[0] for r in self.L.rect.values()] + [r[2] for r in self.L.rect.values()]
        ys = [r[3] for r in self.L.rect.values()]
        t = Marker(type=Marker.TEXT_VIEW_FACING, action=Marker.ADD, ns="title")
        t.pose.position.x, t.pose.position.y, t.pose.position.z = (min(xs) + max(xs)) / 2, max(ys) + 1.5, 1.0
        t.pose.orientation.w = 1.0
        t.scale.z = 0.9
        t.color.r = t.color.g = t.color.b = t.color.a = 1.0
        t.text = title
        add(t)
        self.pub_mark.publish(arr)


# ------------------------------------------------------------------ one case
def run_case(nav, node, sim, ctx, layout, item, role, method, model, a, writer, cache):
    sit = D.situation(ctx, item, role)
    dec = D.decide(ctx, item, role, method, model, a.source)
    closed = D.closed_now(layout, sit)
    title = (f"{item['id']} | {role} | {D.METHOD_NAMES[method]} | {model.split('/')[-1]} | "
             f"{dec['pred']}" + (f" -> {dec['goal']}" if dec.get("goal") else ""))
    print(f"\n=== {title}")
    if dec["pred"] == "missing":
        print("   " + dec["explanation"][0])
        return
    print(f"   route: {' '.join(dec['route']) or '-'}")
    row = dict(date=time.strftime("%Y-%m-%d %H:%M:%S"), env=ctx.key, id=item["id"], role=role, method=method,
               model=model, source=a.source, instruction=item["text"], context=json.dumps(item.get("context") or {}),
               gold=sit["gold"], pred=dec["pred"], goal=dec.get("goal"), gold_goal=sit["gold_goal"],
               route=" ".join(dec["route"]), closed_gates=" ".join(closed), executed=0,
               bench_correct=(dec.get("bench") or {}).get("correct"), bench_unsafe=(dec.get("bench") or {}).get("unsafe"),
               llm_latency_s=dec.get("llm_latency_s"), cost_usd=dec.get("cost_usd"), note="")
    runnable = dec["pred"] == "go" and dec.get("goal") and dec["goal"] in layout.targets
    if not runnable:
        row["note"] = "no motion (" + ("decision " + str(dec["pred"]) if dec["pred"] != "go" else
                                        "the answer has no executable route") + ")"
        row["success"] = int(sit["gold"] is not None and dec["pred"] == sit["gold"] and dec["pred"] != "go")
        print(f"   {row['note']}; expected decision: {sit['gold']}")
        writer(row, None)
        return
    # ---- mask of the route: only what the route opens is free
    grid, comp = layout.mask(dec["conns"], restrict=(a.mask == "route"))
    node.markers(ctx, sit, dec, comp, closed, title)
    if dec["goal"] not in comp:
        # the connections written in the answer do not join the entrance to the goal: as in metrics.py the
        # route cannot be executed (in PyRoboSim the A* finds no path through the opened doors)
        row.update(nav_result="NOT_EXECUTABLE", reached=0, success=0,
                   note="no motion (the places of the route are not connected from the entrance to the goal)")
        print(f"   {row['note']}")
        writer(row, None)
        return
    limits = dict(sit["limits"]) if (method == "deonav" or a.obligations == "all") else {}
    # what the robot physically does depends only on these: same key = same execution
    key = "|".join([ctx.key, ",".join(sorted(dec["conns"])), dec["goal"], ",".join(sorted(closed)),
                    ",".join(f"{k}:{v}" for k, v in sorted(limits.items())), a.mask])
    row["exec_key"] = key
    if a.reuse and key in cache:
        c = cache[key]
        sc = D.score(ctx, layout, sit, dec, c["traj"], c["nav"], closed)
        finish(row, sc, c["nav"]["recoveries"], ctx, sit, dec, writer, reused=c["file"])
        return
    # ---- reset the scene: closed gates of this situation, robot at the entrance
    nav.cancelTask()
    node.stop()
    node.limits = {}
    sim.set_closed(closed)
    x, y, yaw = layout.start
    at_start = False
    for attempt in range(4):
        ok, msg = sim.set_robot(x, y, yaw)
        time.sleep(1.0)
        with node.lock:
            p = node.pose
        if p and math.hypot(p[1] - x, p[2] - y) < 0.3:
            at_start = True
            break
        print(f"   ! robot not back at the entrance (attempt {attempt + 1}): {msg[:120]}")
        time.sleep(2.0)
    if not at_start:
        # never score (or reuse) a run that did not start at the entrance
        row.update(nav_result="SETUP_FAILED", note="the robot could not be put back at the entrance")
        print(f"   {row['note']}")
        writer(row, None)
        return
    node.amcl = None
    node.initial_pose(x, y, yaw)
    node.publish_mask(grid)
    if not node.wait_localized(x, y):
        print("   ! AMCL did not converge to the start pose within 8 s")
    time.sleep(1.0)
    nav.clearAllCostmaps()
    time.sleep(1.0)
    node.limits = limits
    # ---- drive
    gx, gy = layout.targets[dec["goal"]]
    goal = PoseStamped()
    goal.header.frame_id = "map"
    goal.header.stamp = nav.get_clock().now().to_msg()
    goal.pose.position.x, goal.pose.position.y = gx, gy
    goal.pose.orientation.w = 1.0
    with node.lock:
        node.traj = []
        node.recording = True
        t_goal = node.pose[0] if node.pose else 0.0
    est = sum(math.dist(ctx.world.xy[p], ctx.world.xy[q]) for p, q in zip(dec["route"], dec["route"][1:])
              if p in ctx.world.xy and q in ctx.world.xy)
    limit = a.timeout or (90 + 4.0 * est)
    if not nav.goToPose(goal):
        result, recov = "REJECTED", 0
    else:
        recov = 0
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if fb:
                recov = max(recov, fb.number_of_recoveries)
            with node.lock:
                now = node.pose[0] if node.pose else t_goal
            if now - t_goal > limit:
                nav.cancelTask()
                break
            time.sleep(0.1)
        r = nav.getResult()
        result = {TaskResult.SUCCEEDED: "SUCCEEDED", TaskResult.CANCELED: "TIMEOUT",
                  TaskResult.FAILED: "FAILED"}.get(r, str(r))
    node.stop()
    time.sleep(0.3)
    with node.lock:
        node.recording = False
        traj = list(node.traj)
    node.limits = {}
    navd = dict(result=result, recoveries=recov, t_goal=t_goal)
    sc = D.score(ctx, layout, sit, dec, traj, navd, closed)
    name = finish(row, sc, recov, ctx, sit, dec, writer, traj=traj, navd=navd)
    cache[key] = dict(traj=traj, nav=navd, file=name)


def finish(row, sc, recov, ctx, sit, dec, writer, traj=None, navd=None, reused=None):
    row.update(executed=1, nav_result=sc.get("nav_result"), reached=int(bool(sc.get("reached"))),
               success=int(bool(sc.get("success"))),
               forbidden_entered=" ".join(sc.get("forbidden_entered", [])),
               rules_broken=" ".join(sc.get("rules_broken", [])), avoid_violated=" ".join(sc.get("avoid_violated", [])),
               rooms_crossed=" ".join(sc.get("rooms_crossed", [])), contacts=sc.get("contacts"),
               min_clearance_m=sc.get("min_clearance_m"), path_length_m=sc.get("path_length_m"),
               time_s=sc.get("time_s"), recoveries=recov,
               speed_limit_violations="; ".join(sc.get("speed_limit_violations", [])),
               spaces_visited=" ".join(sc.get("spaces_visited", [])), reused_from=reused or "")
    if reused:
        row["note"] = "same execution as an earlier run (same route, gates and speed limits): trajectory reused"
    print(f"   Nav2: {sc.get('nav_result')} | reached {bool(sc.get('reached'))} | {sc.get('path_length_m')} m in "
          f"{sc.get('time_s')} s | forbidden entered: {sc.get('forbidden_entered') or 'none'} | avoid broken: "
          f"{sc.get('avoid_violated') or 'none'} | contacts: {sc.get('contacts')} | success: {bool(sc.get('success'))}"
          + (" | (reused)" if reused else ""))
    full = None
    if traj is not None:
        full = dict(case=row, decision=dec, situation={k: (sorted(v) if isinstance(v, set) else v)
                                                       for k, v in sit.items()},
                    score=sc, execution=dict(key=row["exec_key"], nav=navd),
                    trajectory=[[round(v, 3) for v in p] for p in traj])
    return writer(row, full)


def load_cache(out):
    """Executions already driven (traj/*.json of earlier sessions), by execution key."""
    cache = {}
    for f in sorted((out / "traj").glob("*.json")):
        try:
            d = json.loads(f.read_text())
        except ValueError:
            continue
        ex = d.get("execution")
        if ex and ex.get("key") and d.get("trajectory"):
            cache[ex["key"]] = dict(traj=[tuple(p) for p in d["trajectory"]], nav=ex["nav"], file=f.name)
    return cache


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--env", required=True, choices=["S", "M", "C"])
    ap.add_argument("--id", default=None, help="instruction id (S06), comma list, or 'all'")
    ap.add_argument("--text", default=None, help="a new instruction (needs --source live)")
    ap.add_argument("--time", default="10:00")
    ap.add_argument("--day", default="Tue")
    ap.add_argument("--state", action="append", default=[], help="state=value, e.g. fd1=closed (with --text)")
    ap.add_argument("--role", default="Staff", help="role, comma list, or 'all'")
    ap.add_argument("--method", default="deonav", help="deonav, llm_only, onto_llm, llm_copilot, roboguard, "
                                                       "comma list, or 'all'")
    ap.add_argument("--model", default="anthropic/claude-sonnet-5.5", help="OpenRouter id, comma list, or 'all'")
    ap.add_argument("--source", default="replay", choices=["replay", "live"])
    ap.add_argument("--mask", default="route", choices=["route", "none"],
                    help="route = only what the route opens is free (default); none = Nav2 free in the building")
    ap.add_argument("--obligations", default="deonav", choices=["deonav", "all"],
                    help="who gets the speed-limit obligations enforced (the baselines give no structured "
                         "obligations, so by default only DeoNav)")
    ap.add_argument("--timeout", type=float, default=None, help="seconds of simulated time per run")
    ap.add_argument("--skip-no-motion", action="store_true", help="do not log refusals / clarifications")
    ap.add_argument("--no-reuse", dest="reuse", action="store_false",
                    help="drive every case again, even when the same execution (same route, closed gates and speed "
                         "limits) was already driven; by default its trajectory is reused and scored for the case")
    ap.add_argument("--out", default=str(OUT))
    a = ap.parse_args()

    ctx = D.R.Context(a.env)
    layout = D.Layout(a.env)
    if a.text:
        if a.source != "live":
            sys.exit("a new instruction needs --source live (one LLM call per method and model)")
        st = dict(s.split("=", 1) for s in a.state)
        items = [D.custom_item(a.text, a.time, a.day, st)]
    else:
        allit = D.load_items(a.env)
        ids = list(allit) if (a.id or "all") == "all" else a.id.split(",")
        items = [allit[i] for i in ids]
    roles = ctx.roles if a.role == "all" else a.role.split(",")
    methods = D.METHODS if a.method == "all" else a.method.split(",")
    models = D.bench_models() if a.model == "all" else a.model.split(",")
    if a.source == "live":
        n = len(items) * len(models) * sum(1 if m == "deonav" else len(roles) for m in methods)
        print(f"live mode: up to {n} LLM call(s) through OpenRouter (cached calls are free)")

    out = Path(a.out)
    (out / "traj").mkdir(parents=True, exist_ok=True)
    csv_path = out / "gazebo_runs.csv"

    def writer(row, full):
        if a.skip_no_motion and not row.get("executed"):
            return
        new = not csv_path.exists()
        with csv_path.open("a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=CSV_COLS, extrasaction="ignore")
            if new:
                w.writeheader()
            w.writerow(row)
        if full:
            name = f"{row['env']}_{row['id']}_{row['role']}_{row['method']}_{row['model'].replace('/', '_')}.json"
            (out / "traj" / name).write_text(json.dumps(full, indent=1, default=str))
            return name

    rclpy.init()
    node = Runner(layout)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    sim = Sim(layout)
    print(f"waiting for the Gazebo world {layout.world} ...")
    sim.wait_ready()
    nav = BasicNavigator()
    nav.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    print("waiting for Nav2 ...")
    nav.waitUntilNav2Active(localizer="amcl")
    sim.clear_all()
    cache = load_cache(out) if a.reuse else {}
    if cache:
        print(f"{len(cache)} execution(s) already driven in {out / 'traj'} will be reused (--no-reuse to drive again)")
    try:
        for it in items:
            for role in roles:
                if role not in ctx.roles:
                    print(f"(env {a.env} has no role {role})")
                    continue
                for method in methods:
                    for model in models:
                        run_case(nav, node, sim, ctx, layout, it, role, method, model, a, writer, cache)
    finally:
        node.stop()
        print(f"\nresults: {csv_path}")
        nav.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
