"""Run every scenario in scenarios.yaml and check the expected outcome.

    python3 run_scenarios.py          # all environments
    python3 run_scenarios.py C        # one environment
"""
import json
import sys
from pathlib import Path

import yaml

from query import World

HERE = Path(__file__).resolve().parent


def check(res, exp):
    errs = []
    if res["status"] != exp["status"]:
        errs.append(f"status {res['status']} != {exp['status']}")
    route = res.get("route", [])
    for v in exp.get("via", []):
        if v not in route:
            errs.append(f"route does not pass {v}")
    for v in exp.get("not_via", []):
        if v in route:
            errs.append(f"route passes {v}")
    return errs


def main():
    sc = yaml.safe_load((HERE.parent / "DeoNav-Data" / "benchmark_2d" / "scenarios.yaml").read_text())
    keys = sys.argv[1:] or list(sc)
    results, fails = [], 0
    for k in keys:
        w = World(k)
        for i, s in enumerate(sc[k], 1):
            res = w.query(s["role"], s["goal"], s.get("time", "10:00"), s.get("day", "Tue"),
                          {a: str(b) for a, b in (s.get("states") or {}).items()}, s.get("avoid", []))
            errs = check(res, s["expect"])
            fails += bool(errs)
            res["expected"], res["pass"] = s["expect"], not errs
            results.append(res)
            cond = ", ".join(f"{a}={b}" for a, b in (s.get("states") or {}).items())
            av = f" avoid {s['avoid']}" if s.get("avoid") else ""
            gates = f" gates {res['gates_used']}" if res.get("gates_used") else ""
            ln = f" {res['length_m']} m" if "length_m" in res else ""
            print(f"{'PASS' if not errs else 'FAIL'} {k}{i:02d} {s['role']:<15} -> {s['goal']:<5} "
                  f"{res['time']}{av}{' [' + cond + ']' if cond else ''}: {res['status']}{ln}{gates}"
                  + (f"  !! {errs}" if errs else ""))
    (HERE.parent / "DeoNav-Data" / "results" / "benchmark_2d" / "scenario_results.json").write_text(json.dumps(results, indent=2, default=list))
    print(f"\n{len(results) - fails}/{len(results)} scenarios pass")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
