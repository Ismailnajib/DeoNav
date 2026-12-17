# Robot simulation: from the entrance to the goal

    cd kg/sim
    python3 run_robot.py C --role TrainedOperator --goal F-02 --time 12:30
    python3 run_robot.py S --role Staff --goal S-04 --avoid CM --state fd1=closed
    python3 run_robot.py C --role Visitor --goal F-02 --time 12:30        # refused: picture + explanation, no motion

What happens:
1. The DeoNav arbiter (kg/query.py) decides if the goal is permitted and gives the certified route
   (spaces, doors and gates), the obligations (speed limits...) and the explanation with rule IDs.
2. The PyRoboSim world of the environment is built (env2d/build.py). Every door or junction that is
   not on the certified route is closed, so the robot cannot leave the permitted route.
3. A* (0.1 m grid, robot radius 0.18 m, inflation 0.2 m) plans from the entrance to the goal; PyRoboSim
   executes the path. Speed limits of the arbiter are applied in the spaces where they hold.
4. Output in sim/out/: <env>_<goal>_<role>_<time>.gif and .mp4 (robot, trail, 2D LiDAR rays: 240 degrees,
   4 degree steps, 6 m range) and a .json log (route, gates used, closed connections, path length,
   travel time, execution status).

Options: --day Tue, --avoid CM CS, --state fd1=closed gate_FA=closed, --speedup 8 (simulated seconds per
video second), --fps 12.
