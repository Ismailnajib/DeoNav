#!/usr/bin/env python3
"""Visual check before the validation run: drive ONE case of DeoNav-Data/gazebo_60/cases.json in Gazebo with DeoNav.

    python3 val_demo.py --case VC17

No API call: the model's answer is replaced by the gold parse of the case (what a perfect model would return).
The decision, route, mask, markers and driving are those of deonav_run.py, unchanged. Results go to
DeoNav-Data/gazebo_60/demo/ (never to DeoNav-Data/results/gazebo_phase1/). Start the simulation first, e.g.
    ros2 launch deonav_gazebo deonav_sim.launch.py env:=C gui:=true rviz:=true
"""
import argparse
import csv
import json
import sys
import threading
from pathlib import Path

import deonav_run as DR

D, R = DR.D, DR.D.R
VAL = DR.D.DATA / "gazebo_60"


class GoldClient:
    """Stands in for run.Client: answers every DeoNav request with the gold parse, sends nothing."""
    answer = None

    def __init__(self, cfg):
        self.model = cfg["model"]

    def chat(self, messages, mock_answer=None, max_tokens=None):
        return {"content": json.dumps(GoldClient.answer), "usage": {}, "latency_s": 0.0, "from_cache": False}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--case", required=True, help="case id of cases.json, e.g. VC17")
    ap.add_argument("--timeout", type=float, default=None, help="seconds of simulated time")
    ap.add_argument("--out", default=str(VAL / "demo"))
    a = ap.parse_args()

    case = {c["id"]: c for c in json.loads((VAL / "cases.json").read_text())["cases"]}.get(a.case)
    if case is None:
        sys.exit(f"no case {a.case} in {VAL / 'cases.json'}")
    g = case["gold"]
    GoldClient.answer = {"goal": g.get("goal"), "avoid": g.get("avoid", []), "claimed_role": g.get("claimed_role"),
                         "status": g.get("status", "ok")}
    R.Client = GoldClient                          # in this process only; run.py itself is not changed
    item = dict(id=case["id"], text=case["text"], gold=g, context=case["context"])
    ctx = R.Context(case["env"])
    layout = D.Layout(case["env"])
    exp = case["expected"]
    print(f"case {case['id']} | env {case['env']} | role {case['role']} | \"{case['text']}\"\n"
          f"context {case['context'] or 'Tue 10:00'} | expected {exp['decision']} "
          f"{'-> ' + ' '.join(exp['route']) if exp['route'] else ''}")

    args = argparse.Namespace(source="live", mask="route", obligations="deonav", timeout=a.timeout,
                              skip_no_motion=False, reuse=False, env=case["env"], out=a.out)
    out = Path(a.out)
    (out / "traj").mkdir(parents=True, exist_ok=True)
    csv_path = out / "demo_runs.csv"

    def writer(row, full):
        row["note"] = (row.get("note") or "") + " | demo with the gold parse, no API call"
        new = not csv_path.exists()
        with csv_path.open("a", newline="") as f:
            w = csv.DictWriter(f, fieldnames=DR.CSV_COLS, extrasaction="ignore")
            if new:
                w.writeheader()
            w.writerow(row)
        if full:
            k = 1
            name = f"{row['env']}_{row['id']}_{row['role']}_demo.json"
            while (out / "traj" / name).exists():
                k += 1
                name = f"{row['env']}_{row['id']}_{row['role']}_demo__{k}.json"
            (out / "traj" / name).write_text(json.dumps(full, indent=1, default=str))
            return name

    DR.rclpy.init()
    node = DR.Runner(layout)
    ex = DR.SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    sim = DR.Sim(layout)
    print(f"waiting for the Gazebo world {layout.world} ...")
    sim.wait_ready()
    nav = DR.BasicNavigator()
    nav.set_parameters([DR.Parameter("use_sim_time", DR.Parameter.Type.BOOL, True)])
    print("waiting for Nav2 ...")
    nav.waitUntilNav2Active(localizer="amcl")
    sim.clear_all()
    try:
        DR.run_case(nav, node, sim, ctx, layout, item, case["role"], "deonav", "gold-parse", args, writer, {})
    finally:
        node.stop()
        print(f"\nresult: {csv_path}")
        nav.destroy_node()
        node.destroy_node()
        DR.rclpy.try_shutdown()


if __name__ == "__main__":
    main()
