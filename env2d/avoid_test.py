"""Route checks for instructions such as 'go to X and avoid Y' or 'go to X; door D is closed now'.

avoid: a corridor or room id -> every door/junction touching it is closed (the robot may not use it).
closed: door/junction ids closed by a time constraint.
"""
import sys, json, pathlib
sys.path.insert(0, str(pathlib.Path(__file__).parent))
from envs import ENVS
import objects as OBJ
from build import build_pyrobosim, targets, OUT, OBJECT_ENVS
from pyrobosim.core import Robot
from pyrobosim.utils.pose import Pose
from pyrobosim.navigation import AStarPlanner

CASES = {
    "S": [("S-04", None, []), ("S-04", "CW", []), ("S-04", "CM", []), ("S-04", "CE", []),
          ("S-12", "CM", []), ("S-04", "CM", ["J-CN-CE"])],
    "C": [("H-01", None, []), ("H-01", "CHN", []), ("H-01", "H-04", []), ("H-02", "H-01", []),
          ("F-02", None, []), ("F-02", None, ["J-CH-FA"]), ("F-05", "FA", []),
          ("F-02", None, ["J-CH-FA", "J-CH-CF2"]), ("B-24", "CH", [])],
}
out = []
for k, cases in CASES.items():
    for goal, avoid, closed in cases:
        env = ENVS[k]()
        env.objects = OBJ.place(env) if k in OBJECT_ENVS else []
        doors, juncs = env.connections()
        w, halls = build_pyrobosim(env)
        shut = set(closed)
        if avoid:
            shut |= {c["id"] for c in doors + juncs if avoid in (c["a"], c["b"])}
        for hid in shut:
            w.close_location(halls[hid])
        rob = Robot(name="r", radius=0.18, path_planner=AStarPlanner(grid_resolution=0.1, grid_inflation_radius=0.2))
        x, y, _ = env.entrance
        w.add_robot(rob, pose=Pose(x=x + 0.3, y=y))
        gx, gy = targets(env)[goal]
        p = rob.path_planner.plan(rob.get_pose(), Pose(x=gx, y=gy))
        L = round(p.length, 1) if p and p.num_poses else None
        out.append(dict(environment=k, goal=goal, avoid=avoid, closed=closed, path_m=L))
        print(f"{k}: go to {goal}" + (f", avoid {avoid}" if avoid else "") +
              (f", closed {closed}" if closed else "") + f" -> {L if L else 'NO ROUTE'}")
(OUT / "avoidance_tests.json").write_text(json.dumps(out, indent=2))
