#!/usr/bin/env bash
# Rebuild everything, in order, and run all the checks (run it with the project Python environment activated).
#   bash run_all.sh            # all three environments
#   bash run_all.sh S          # one environment (S, M or C)
set -e
ENVS="${@:-S M C}"
HERE="$(cd "$(dirname "$0")" && pwd)"

echo "== 1. Environments (PyRoboSim worlds, plans, reachability) =="
cd "$HERE/env2d" && python3 build.py $ENVS

echo "== 2. Copy the topologies to the knowledge-graph folder =="
for e in $ENVS; do cp "$HERE/env2d/out/env_${e}_topology.json" "$HERE/DeoNav-Data/knowledge/topology/"; done

echo "== 3. Knowledge graphs (ontology + rules -> .ttl, SHACL, clingo facts) =="
cd "$HERE/kg" && python3 build_kg.py $ENVS

echo "== 4. Test scenarios =="
python3 run_scenarios.py $ENVS

echo "== 5. Independent audit of the arbiter and planner =="
python3 audit.py 600

echo "== 6. Figures =="
if command -v dot >/dev/null 2>&1; then python3 viz_kg.py; else echo "Graphviz not installed: skipped"; fi
python3 viz_arch.py && python3 viz_arch_simple.py

echo "== done =="
