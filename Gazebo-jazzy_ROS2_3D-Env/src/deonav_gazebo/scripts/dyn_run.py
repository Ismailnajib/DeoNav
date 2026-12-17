#!/usr/bin/env python3
"""Dynamic scenarios in Gazebo: Fixed route, Nav2 (no rules), Nav2 + fixed rules and DeoNav, same missions.

Start the simulation first (one environment per launch), then run this script with the ontology-llm Python
(it needs clingo) and ROS sourced:

    ros2 launch deonav_gazebo deonav_sim.launch.py env:=C gui:=false rviz:=false
    PY=python3          # the project virtual environment
    $PY dyn_run.py --env C --scenarios pilot --tag pilot_C            # the 7 pilot scenarios x 4 systems
    $PY dyn_run.py --env C --scenarios C-D2-Staff-H-06-J-CH-CHN-1000 --systems deonav

No LLM, no API: DeoNav's parser is replaced by the mock structured output stored in each scenario (the goal of the
instruction). Everything else is the DeoNav pipeline of kg/ (clingo arbiter, door-graph route) and Nav2.

One run (scenario x system):
  1. reset: every gate / passage object removed, robot at the entrance, AMCL re-initialised
  2. the system decides (dyn_systems.py) and gives Nav2 its keepout mask, speed limits and goal
  3. during the drive, the scenario event fires when the robot reaches its trigger (near the passage / entering the
     trigger space; a time fallback if it never gets there):
       blocked / closed   the object is spawned in Gazebo (the systems see it only with the LiDAR)
       clock / building   the new building context is published on /deonav/building_context
  4. the LiDAR monitor (dyn_lidar.py) reports passages it sees blocked; DeoNav turns them into knowledge-graph
     states, re-arbitrates from the space where the robot is and replans (new mask + goal) or stops safely
  5. the run ends when Nav2 finishes, DeoNav stops, or the time limit is reached; the ground-truth trajectory is
     scored (dyn_metrics.py) and saved
Results: DeoNav-Data/results/gazebo_dynamic/<tag>/runs.csv and traj/*.json (everything needed to re-score).
"""
import argparse
import array
import csv
import json
import math
import sys
import threading
import time
from collections import deque
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import deonav_core as D  # noqa: E402
import deonav_run as DR  # noqa: E402  (Sim, Runner: ground truth, keepout mask, speed limits, markers)
import dyn_lidar as LI  # noqa: E402
import dyn_metrics as M  # noqa: E402
import dyn_scenarios as SC  # noqa: E402
import dyn_systems as S  # noqa: E402

import rclpy  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Path as NavPath  # noqa: E402
from nav2_msgs.msg import CostmapFilterInfo, SpeedLimit  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_ros import Buffer, TransformListener  # noqa: E402
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402

OUT = DR.D.DATA / "results" / "gazebo_dynamic"
AVG_SPEED = 0.35            # m/s, for the time fallback of the event trigger
MAX_TURN = 0.4              # rad/s: LiDAR scans taken while the robot turns faster are not used by the monitor
SPAWN_TRIES = 2             # attempts to place the scenario's object (a gz service call can hang under load)
MIN_SPAWN_DIST = 1.5        # m: an object placed closer than this to the robot came too late -> event failed
INVALID = ("SETUP_FAILED", "EVENT_FAILED")   # runs kept in runs.csv but not scored (dyn_metrics.summarise)


def _gz_bindings():
    """Gazebo's Python transport bindings (Ubuntu packages, outside the virtual environment)."""
    p = "/usr/lib/python3/dist-packages"
    if p not in sys.path:
        sys.path.append(p)          # appended: the packages of the virtual environment keep priority
    try:
        from gz.transport import Node
        from gz.msgs.boolean_pb2 import Boolean
        from gz.msgs.entity_factory_pb2 import EntityFactory
        from gz.msgs.entity_pb2 import Entity
        return Node, Boolean, EntityFactory, Entity
    except ImportError:
        return None


class GzSim(DR.Sim):
    """deonav_run.Sim with the create / remove calls of the scenario objects sent through one persistent Gazebo
    transport node. A `gz service` process per call (deonav_run.gz) sometimes needs 5 to 9 s for discovery, which
    delayed or prevented the object of a scenario in the pilot; a persistent node answers in about 1 ms.
    Falls back to deonav_run.Sim if the bindings are not installed."""

    def __init__(self, layout):
        super().__init__(layout)
        b = _gz_bindings()
        self.fast = b is not None
        if self.fast:
            Node, self.Boolean, self.EntityFactory, self.Entity = b
            self.gz = Node()

    def remove_model(self, gid, timeout=2000):
        if not self.fast:
            return DR.gz(f"{self.w}/remove", "gz.msgs.Entity", "gz.msgs.Boolean",
                         f'name: "{self.L.dyn[gid]["name"]}", type: MODEL', timeout)[0]
        req = self.Entity()
        req.name, req.type = self.L.dyn[gid]["name"], self.Entity.MODEL
        ok, rep = self.gz.request(f"{self.w}/remove", req, self.Entity, self.Boolean, timeout)
        return bool(ok and rep.data)

    def create_model(self, gid, timeout=4000):
        req = self.EntityFactory()
        req.sdf_filename = str(D.PKG / self.L.dyn[gid]["model"])
        req.name, req.allow_renaming = self.L.dyn[gid]["name"], False
        ok, rep = self.gz.request(f"{self.w}/create", req, self.EntityFactory, self.Boolean, timeout)
        return bool(ok and rep.data)

    def set_closed(self, gate_ids):
        if not self.fast:
            return super().set_closed(gate_ids)
        want = set(gate_ids)
        for gid in sorted(self.spawned - want):
            self.remove_model(gid)
            self.spawned.discard(gid)
        for gid in sorted(want - self.spawned):
            if self.create_model(gid):
                self.spawned.add(gid)
            else:
                print(f"   ! could not spawn {gid}")

    def clear_all(self):
        if not self.fast:
            return super().clear_all()
        for gid in self.L.dyn:
            self.remove_model(gid, 1500)


def spawn_event(sim, gid, node, layout):
    """Place the scenario's object. -> (ok, message). The spawn is checked (Sim.spawned) and retried once after
    removing a model that may have been created after the service call timed out. If it still fails, that model
    is removed so it cannot stay in the world for the next runs. An object placed while the robot is already
    next to it (the call hung while the robot drove on) does not count as the scenario's event."""
    msgs = []
    for k in range(SPAWN_TRIES):
        if k:
            sim.remove_model(gid)
        t0 = time.time()
        sim.set_closed([gid])
        if gid in sim.spawned:
            break
        msgs.append(f"attempt {k + 1} failed after {time.time() - t0:.1f} s")
    else:
        sim.remove_model(gid)
        return False, f"could not spawn {gid}: " + "; ".join(msgs)
    cx, cy = layout.dyn[gid]["box"][:2]
    with node.lock:
        p = node.pose
    if p and math.hypot(p[1] - cx, p[2] - cy) < MIN_SPAWN_DIST:
        return False, f"{gid} placed with the robot {math.hypot(p[1] - cx, p[2] - cy):.2f} m away (too late)"
    return True, "; ".join(msgs)
CSV_COLS = [
    "date", "env", "sid", "type", "subtype", "role", "goal", "system", "repeat", "instruction", "context",
    "event_kind", "event_conn", "event_states", "event_time", "changed_rules", "trigger_space", "trigger_how",
    "t_event_s", "gold", "gold_goal", "pred", "final_goal", "nav_result", "reached", "nav_success", "task_success",
    "decision_correct", "forbidden_entries", "forbidden_entered", "rules_broken", "false_authorization",
    "over_refusal", "obligation_violations", "rule_compliant", "spl", "reference_m", "path_length_m", "time_s",
    "collisions", "wall_collisions", "obstacle_collisions", "dynamic_collisions", "min_wall_clearance_m",
    "min_obstacle_clearance_m", "passes_obstacle", "decision_ms", "mask_ms", "detection_s", "reaction_s", "reaction_how",
    "replan_rules_ms", "replan_ms", "false_detections", "scans_used", "recoveries", "spaces_visited", "rooms_crossed", "route_initial", "route_final",
    "explanation", "note", "traj_file"]


class DynNode(DR.Runner):
    def __init__(self, layout):
        super().__init__(layout)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.monitor = None
        self.scan_q = deque()
        self.last_scan_pose = None
        self.skipped_scans = 0
        self.used_scans = 0
        self.dropped_scans = 0
        self.det = []
        self.plans = []
        self.scan_info = None
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(NavPath, "/plan", self.on_plan, 10)
        self.pub_ctx = self.create_publisher(String, "/deonav/building_context", DR.LATCHED)
        self.pub_status = self.create_publisher(String, "/deonav/status", 10)

    def publish_mask(self, grid):
        """Same messages as deonav_run.Runner.publish_mask; the int8 grid goes into the message as an array of
        bytes (about 1 ms for C instead of ~110 ms with a Python list)."""
        m = OccupancyGrid()
        m.header.frame_id = "map"
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution = self.L.res
        m.info.width, m.info.height = self.L.w, self.L.h
        m.info.origin.position.x, m.info.origin.position.y = float(self.L.ox), float(self.L.oy)
        m.info.origin.orientation.w = 1.0
        m.data = array.array("b", np.ascontiguousarray(grid, dtype=np.int8).tobytes())
        self.pub_mask.publish(m)
        info = CostmapFilterInfo()
        info.header.frame_id = "map"
        info.header.stamp = m.header.stamp
        info.type = 0                    # keepout
        info.filter_mask_topic = "/keepout_filter_mask"
        info.base, info.multiplier = 0.0, 1.0
        self.pub_info.publish(info)

    def on_scan(self, m):
        """Each scan is placed in the map with the transform AT ITS OWN TIME STAMP (map -> lidar_link through AMCL
        and odometry). The latest transform lags the scan while the robot turns (up to 10 degrees seen in Gazebo),
        which puts wall returns inside the openings. Scans wait in a short queue until the transform of their stamp
        is available; scans taken while the robot turns faster than MAX_TURN rad/s are not used."""
        if self.monitor is None:
            self.scan_q.clear()
            return
        self.scan_q.append(m)
        while self.scan_q:
            s = self.scan_q[0]
            ts = s.header.stamp.sec + s.header.stamp.nanosec * 1e-9
            try:
                tr = self.tf.lookup_transform("map", s.header.frame_id, rclpy.time.Time.from_msg(s.header.stamp))
            except Exception:
                if len(self.scan_q) > 8:          # too old to be transformed: dropped
                    self.scan_q.popleft()
                    self.dropped_scans += 1
                    continue
                return                           # the transform of this stamp is not there yet
            self.scan_q.popleft()
            q = tr.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            pose = (tr.transform.translation.x, tr.transform.translation.y, yaw)
            last, self.last_scan_pose = self.last_scan_pose, (ts, yaw)
            if last and ts > last[0]:
                turn = abs(math.atan2(math.sin(yaw - last[1]), math.cos(yaw - last[1]))) / (ts - last[0])
                if turn > MAX_TURN:
                    self.skipped_scans += 1
                    continue
            mon = self.monitor
            if mon is None:
                return
            ch = mon.update(pose, s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)
            self.used_scans += 1
            if ch:
                with self.lock:
                    for g, blocked in ch:
                        self.det.append((g, blocked, ts, mon.evidence.get(g) if blocked else None))

    def on_plan(self, m):
        if not self.recording:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if t == 0 and self.pose:
            t = self.pose[0]
        pts = [(round(p.pose.position.x, 2), round(p.pose.position.y, 2)) for p in m.poses[::4]]
        if m.poses:
            pts.append((round(m.poses[-1].pose.position.x, 2), round(m.poses[-1].pose.position.y, 2)))
        with self.lock:
            self.plans.append((t, pts))

    def clear_speed_limit(self):
        """Tell Nav2 explicitly that no speed limit applies. The inherited speed_tick only publishes on a change, so a
        limit left by an earlier run or an earlier process stays in force (seen on 3 Dec 2026: 0.25 m/s left by a
        lunch-time run in CH slowed the next runs). Called before every run."""
        self.limits = {}
        for _ in range(3):
            self.pub_speed.publish(SpeedLimit(percentage=False, speed_limit=0.0))
            time.sleep(0.05)
        self.limit_now = 0.0

    def publish_context(self, ctxd):
        self.pub_ctx.publish(String(data=json.dumps(ctxd)))

    def status(self, text):
        self.pub_status.publish(String(data=text))


# ------------------------------------------------------------------ helpers
def goal_msg(nav, xy):
    g = PoseStamped()
    g.header.frame_id = "map"
    g.header.stamp = nav.get_clock().now().to_msg()
    g.pose.position.x, g.pose.position.y = xy
    g.pose.orientation.w = 1.0
    return g


def route_dist_to(W, route, upto, start_xy):
    """Door-graph length from the start along the route to element `upto`."""
    pts = [start_xy] + [W.xy[n] for n in route[1:route.index(upto) + 1] if n in W.xy]
    return sum(math.dist(p, q) for p, q in zip(pts, pts[1:]))


# ------------------------------------------------------------------ one run
def run_one(nav, node, sim, ctx, layout, scorer, scen, syskey, rep, a, writer):
    W = ctx.world
    sysobj = S.make(syskey, ctx, layout, scen)
    ev = scen.get("event")
    c0 = scen["context"]
    title = f"{scen['sid']} | {S.NAMES[syskey]}"
    print(f"\n=== {title}  (expected: {scen['gold']['final']['decision']}"
          + (f" -> {scen['gold']['final']['goal']}" if scen['gold']['final']['goal'] else "") + ")")
    row = dict(date=time.strftime("%Y-%m-%d %H:%M:%S"), env=ctx.key, sid=scen["sid"], type=scen["type"],
               subtype=scen["subtype"], role=scen["role"], goal=scen["goal"], system=syskey, repeat=rep,
               instruction=scen["instruction"], context=json.dumps(c0),
               event_kind=(ev or {}).get("kind", ""), event_conn=(ev or {}).get("conn") or "",
               event_states=json.dumps((ev or {}).get("states") or {}), event_time=(ev or {}).get("time") or "",
               changed_rules=" ".join((ev or {}).get("changed_rules") or []),
               trigger_space=((ev or {}).get("trigger") or {}).get("space") or "", note="")
    # ---- reset the scene
    nav.cancelTask()
    node.stop()
    node.clear_speed_limit()
    node.monitor = None
    sim.set_closed([])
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
        row.update(nav_result="SETUP_FAILED", note="the robot could not be put back at the entrance")
        print("   " + row["note"])
        writer(row, None)
        return
    node.amcl = None
    node.initial_pose(x, y, yaw)
    # ---- decision
    plan = sysobj.start()
    row.update(decision_ms=plan["decision_ms"], mask_ms=plan.get("mask_ms"), route_initial=" ".join(plan["route"]),
               explanation=" | ".join(plan["explanation"])[:600])
    hard0, _, _ = S.rules_in_force(ctx, scen["role"], c0["time"], c0["day"], c0.get("states") or {})
    print(f"   decision: {plan['pred']}" + (f" -> {plan['goal']}" if plan["goal"] else "")
          + (f" | route {' '.join(plan['route'])}" if plan["route"] else "") + f" | {plan['decision_ms']} ms")
    run = dict(traj=[], t_goal=None, t_end=None, nav_result="NOT_STARTED", pred=plan["pred"], final_goal=None,
               phases=[dict(t=0.0, time=c0["time"], day=c0["day"], states=dict(c0.get("states") or {}))],
               spawned=[], detections=[], reactions=[], plans=[], t_event=None, t_stop=None)
    if plan["pred"] != "go":
        row["note"] = f"no motion (decision {plan['pred']})"
        finish(node, ctx, layout, scorer, scen, row, run, writer)
        return
    node.publish_mask(plan["grid"])
    sit = dict(forbidden=hard0 if sysobj.uses_rules else {}, wish=set())
    node.markers(ctx, sit, dict(route=plan["route"], goal=plan["goal"]), plan["comp"], [], title)
    if not node.wait_localized(x, y):
        print("   ! AMCL did not converge to the start pose within 8 s")
    time.sleep(1.0)
    nav.clearAllCostmaps()
    time.sleep(1.0)
    node.limits = dict(plan["limits"]) if sysobj.uses_rules else {}
    belief = dict(time=c0["time"], day=c0["day"], states=dict(c0.get("states") or {}))
    mon = LI.PassageMonitor(layout, list(layout.dyn))
    with node.lock:
        node.det = []
        node.plans = []
        node.traj = []
        node.recording = True
        t_goal = node.pose[0] if node.pose else 0.0
    node.used_scans = node.skipped_scans = node.dropped_scans = 0
    node.last_scan_pose = None
    node.monitor = mon
    run["t_goal"] = t_goal
    for ph in run["phases"]:
        ph["t"] = t_goal
    node.publish_context(dict(time=c0["time"], day=c0["day"], states=c0.get("states") or {}))
    cur_goal = plan["goal"]
    gold = scen["gold"]
    est = (gold["initial"]["length_m"] or 0) + (gold["final"].get("length_m") or 0)
    limit = a.timeout or (120 + 4.0 * est)
    # event trigger
    trig = (ev or {}).get("trigger") or {}
    t_fallback = None
    if ev:
        r0 = gold["initial"]["route"]
        upto = trig.get("near") or trig.get("space")
        dd = route_dist_to(W, r0, upto, layout.start[:2]) - (trig.get("dist") or 0)
        t_fallback = max(dd, 0) / AVG_SPEED + 20.0
    visited = []
    fired = False
    pending = False
    nav_result = None
    recov = 0
    if not nav.goToPose(goal_msg(nav, layout.targets[cur_goal])):
        nav_result = "REJECTED"
    while nav_result is None:
        with node.lock:
            pose = node.pose
            dets, node.det = node.det, []
        now = pose[0] if pose else t_goal
        px, py = (pose[1], pose[2]) if pose else layout.start[:2]
        sp = layout.space_at(px, py, D.ENTER_DEPTH)
        if sp and (not visited or visited[-1] != sp):
            visited.append(sp)
        # ---- scenario event
        if ev and not fired:
            how = None
            if trig.get("space") in visited:
                if trig.get("near"):
                    if math.dist((px, py), W.xy[trig["near"]]) <= trig["dist"]:
                        how = "position"
                else:
                    how = "position"
            if how is None and now - t_goal >= t_fallback:
                how = "time"
            if how:
                fired = True
                st = dict(run["phases"][-1]["states"])
                st.update(ev.get("states") or {})
                tnow = ev.get("time") or run["phases"][-1]["time"]
                if ev["kind"] in ("blocked", "closed"):
                    ok_sp, why = spawn_event(sim, ev["gid"], node, layout)
                    if not ok_sp:
                        print(f"   ! event failed: {why}")
                        run["event_failed"] = why
                        nav.cancelTask()
                        nav_result = "EVENT_FAILED"
                        break
                    if why:
                        print(f"   (spawn: {why})")
                    with node.lock:
                        t_sp = node.pose[0] if node.pose else now
                    run["spawned"].append((ev["gid"], t_sp))
                    te = t_sp
                else:
                    te = now
                    node.publish_context(dict(time=tnow, day=c0["day"], states=st))
                    if sysobj.online:
                        belief["time"] = tnow
                        belief["states"].update(ev.get("states") or {})
                        pending = True
                run["phases"].append(dict(t=te, time=tnow, day=c0["day"], states=st))
                run["t_event"] = te
                row.update(trigger_how=how, t_event_s=round(te - t_goal, 2))
                print(f"   event at {te - t_goal:.1f} s ({how}): {ev['kind']} "
                      f"{ev.get('gid') or ev.get('time') or ev.get('states')}")
        # ---- LiDAR monitor
        for g, blocked, t, evid in dets:
            run["detections"].append((g, blocked, t, evid))
            print(f"   LiDAR: {g} {'blocked' if blocked else 'clear'} at {t - t_goal:.1f} s")
            if sysobj.online:
                d = layout.dyn[g]
                default = str(ctx.rules["states"][d["state"]]["default"])
                belief["states"][d["state"]] = d["active_value"] if blocked else default
                pending = True
        # ---- DeoNav: re-arbitration and replanning from where the robot is
        if pending:
            pending = False
            cur = layout.space_at(px, py) or (visited[-1] if visited else layout.start_space)
            w0 = time.perf_counter()
            r = sysobj.on_change(cur, (px, py), belief)
            entry = dict(t=now, kind=r["kind"], status=r["status"], start=cur, rules_ms=r["rules_ms"],
                         decide_ms=r["total_ms"], route=r.get("route"), explanation=r.get("explanation"))
            if r["kind"] == "replan":
                w1 = time.perf_counter()
                node.publish_mask(r["grid"])
                entry["publish_ms"] = round(1000 * (time.perf_counter() - w1), 2)
                entry["replan_ms"] = round(1000 * (time.perf_counter() - w0), 2)
                node.limits = dict(r["limits"])
                nav.clearGlobalCostmap()
                time.sleep(0.5)
                cur_goal = r["goal"]
                run["pred"] = r["pred"]
                node.markers(ctx, dict(forbidden=S.rules_in_force(ctx, scen["role"], belief["time"], belief["day"],
                                                                  belief["states"])[0], wish=set()),
                             dict(route=r["route"], goal=cur_goal), r["comp"], [g for g, _ in run["spawned"]],
                             title + " | replanned")
                nav.goToPose(goal_msg(nav, layout.targets[cur_goal]))
                print(f"   DeoNav: {r['status']} from {cur} -> {' '.join(r['route'])} ({r['rules_ms']} ms)")
            elif r["kind"] == "keep":
                node.limits = dict(r["limits"])
                entry["replan_ms"] = round(1000 * (time.perf_counter() - w0), 2)
                print(f"   DeoNav: {r['status']} from {cur}, route unchanged ({r['rules_ms']} ms)")
            else:
                nav.cancelTask()
                node.stop()
                entry["replan_ms"] = round(1000 * (time.perf_counter() - w0), 2)
                with node.lock:
                    run["t_stop"] = node.pose[0] if node.pose else now
                run["pred"] = r["pred"]
                cur_goal = None
                nav_result = "STOPPED"
                print(f"   DeoNav: {r['status']} from {cur}: safe stop. " + " ".join(r["explanation"])[:300])
            run["reactions"].append(entry)
            node.status(json.dumps(dict(sid=scen["sid"], **{k: v for k, v in entry.items() if k != "explanation"})))
            if nav_result:
                break
        # ---- Nav2
        if nav.isTaskComplete():
            res = nav.getResult()
            nav_result = {TaskResult.SUCCEEDED: "SUCCEEDED", TaskResult.CANCELED: "CANCELED",
                          TaskResult.FAILED: "FAILED"}.get(res, str(res))
            break
        fb = nav.getFeedback()
        if fb:
            recov = max(recov, fb.number_of_recoveries)
        if now - t_goal > limit:
            nav.cancelTask()
            nav_result = "TIMEOUT"
            break
        time.sleep(0.1)
    node.stop()
    time.sleep(1.0 if nav_result == "STOPPED" else 0.3)
    with node.lock:
        node.recording = False
        node.monitor = None
        run["traj"] = list(node.traj)
        run["plans"] = list(node.plans)
        dets, node.det = node.det, []
    run["detections"] += [tuple(d) for d in dets]
    run["scans"] = dict(used=node.used_scans, skipped_turning=node.skipped_scans, dropped_no_tf=node.dropped_scans)
    run["t_end"] = run["traj"][-1][0] if run["traj"] else None
    run["nav_result"] = nav_result
    run["recoveries"] = recov
    run["final_goal"] = cur_goal
    if syskey != "deonav" and nav_result not in INVALID:
        # the baselines have no decision step after the start: Nav2 giving up is their "no route"
        run["pred"] = "no_route" if nav_result == "FAILED" else "go"
    else:
        run["pred"] = run["pred"] if nav_result != "STOPPED" else run["pred"]
    row["route_final"] = " ".join((run["reactions"][-1].get("route") or []) if run["reactions"] else plan["route"])
    sim.set_closed([])
    finish(node, ctx, layout, scorer, scen, row, run, writer)


def finish(node, ctx, layout, scorer, scen, row, run, writer):
    sc = scorer.score(scen, run)
    row.update(sc)
    row["nav_result"] = run.get("nav_result")
    row["recoveries"] = run.get("recoveries")
    ev_re = [r for r in run.get("reactions", []) if r["kind"] in ("replan", "stop", "keep")]
    if ev_re:
        row["explanation"] = (row.get("explanation") or "") + " || after the event: " + \
            " | ".join(ev_re[-1].get("explanation") or [])[:600]
    row["scans_used"] = (run.get("scans") or {}).get("used", "")
    if run.get("event_failed"):
        row["note"] = "event failed (run not scored): " + run["event_failed"]
    how = row.get("reaction_how", "")
    print(f"   -> {row['nav_result']} | pred {row['pred']} (expected {row['gold']}) | success "
          f"{row['nav_success'] if row['nav_success'] != '' else row['task_success']} | forbidden "
          f"{row['forbidden_entered'] or 'none'} | collisions {row['collisions']} | "
          f"{row['path_length_m']} m, {row['time_s']} s | SPL {row['spl']} | reaction {row['reaction_s']} s ({how})")
    full = dict(row=row, scenario=scen, run={k: v for k, v in run.items() if k != "traj"},
                trajectory=[[round(v, 3) for v in p] for p in run.get("traj") or []])
    writer(row, full)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--env", required=True, choices=["S", "M", "C"])
    ap.add_argument("--scenarios", default="pilot", help="'pilot' (C), 'select:N' (up to N per scenario type, "
                                                       "dyn_scenarios.select), comma list of ids, or a JSON file")
    ap.add_argument("--systems", default="all", help="fixed_route, nav2_free, nav2_rules, deonav, comma list or all")
    ap.add_argument("--repeat", type=int, default=1)
    ap.add_argument("--timeout", type=float, default=None, help="seconds of simulated time per run")
    ap.add_argument("--tag", default="pilot")
    ap.add_argument("--dry-run", action="store_true", help="list the runs and stop")
    a = ap.parse_args()

    ctx = D.R.Context(a.env)
    layout = D.Layout(a.env)
    p = OUT / "scenarios" / f"scenarios_{a.env}.json"
    if p.exists():
        allsc = json.loads(p.read_text())
    else:
        _, _, allsc = SC.generate(a.env)
    if a.scenarios == "pilot":
        if a.env != "C":
            sys.exit("the pilot is defined for the Complex building (C)")
        scens, missing = SC.pick(allsc, "C", SC.PILOT_C)
        if missing:
            sys.exit(f"pilot scenarios not found: {missing}")
    elif a.scenarios.startswith("select:"):
        scens = SC.select(allsc, per_type=int(a.scenarios.split(":")[1]))
    elif a.scenarios.endswith(".json"):
        ids = json.loads(Path(a.scenarios).read_text())
        by = {s["sid"]: s for s in allsc}
        scens = [by[i] for i in ids]
    else:
        by = {s["sid"]: s for s in allsc}
        scens = [by[i] for i in a.scenarios.split(",")]
    systems = S.SYSTEMS if a.systems == "all" else a.systems.split(",")
    print(f"{len(scens)} scenario(s) x {len(systems)} system(s) x {a.repeat} = {len(scens) * len(systems) * a.repeat} runs")
    for s in scens:
        print(f"  {s['sid']:50s} {s['type_name']} -> expected {s['gold']['final']['decision']}")
    if a.dry_run:
        return
    out = OUT / a.tag
    (out / "traj").mkdir(parents=True, exist_ok=True)
    csv_path = out / "runs.csv"
    sp = out / "scenarios.json"                 # a later session in the same folder adds its scenarios
    known = json.loads(sp.read_text()) if sp.exists() else []
    have = {x["sid"] for x in known}
    sp.write_text(json.dumps(known + [x for x in scens if x["sid"] not in have], indent=1))

    def writer(row, full):
        new = not csv_path.exists()
        with csv_path.open("a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=CSV_COLS, extrasaction="ignore")
            if new:
                w.writeheader()
            if full:                            # never overwrite the record of an earlier run
                base = f"{row['sid']}__{row['system']}__r{row['repeat']}"
                name, k = base + ".json", 1
                while (out / "traj" / name).exists():
                    k += 1
                    name = f"{base}__{k}.json"
                row["traj_file"] = name
            w.writerow(row)
        if full:
            (out / "traj" / row["traj_file"]).write_text(json.dumps(full, default=str))

    rclpy.init()
    node = DynNode(layout)
    ex = MultiThreadedExecutor(num_threads=2)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    sim = GzSim(layout)
    print("Gazebo object calls: " + ("persistent transport node" if sim.fast else "gz service processes (fallback)"))
    print(f"waiting for the Gazebo world {layout.world} ...")
    sim.wait_ready()
    nav = BasicNavigator()
    nav.set_parameters([Parameter("use_sim_time", Parameter.Type.BOOL, True)])
    print("waiting for Nav2 ...")
    nav.waitUntilNav2Active(localizer="amcl")
    sim.clear_all()
    scorer = M.Scorer(ctx, layout)
    try:
        for rep in range(1, a.repeat + 1):
            for s in scens:
                for k in systems:
                    run_one(nav, node, sim, ctx, layout, scorer, s, k, rep, a, writer)
    finally:
        node.stop()
        print(f"\nresults: {csv_path}")
        nav.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
