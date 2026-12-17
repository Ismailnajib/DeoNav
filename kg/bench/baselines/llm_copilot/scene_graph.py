"""Structured language encoding of the building graph, in the manner of MoMa-LLM.

MoMa-LLM (Honerkamp et al., IEEE RA-L 2024) builds a hierarchical scene graph (rooms, the objects in them, and a
navigational graph between rooms), extracts the task-relevant part, and encodes it as compact structured text
for the LLM: the current room, then each room with what it contains, closed doors, and distances.
Their code (github.com/robot-learning-freiburg/MoMa-LLM) is under a proprietary Toyota Motor Europe licence,
so nothing is copied: this encoder is written from the paper's description for the DeoNav building graph.

The DeoNav building is known in advance, so there is no exploration: the graph is complete.
Hierarchy used here: building -> corridors -> rooms that open on each corridor (with their door), plus the
corridor-to-corridor passages and gates, and which doors, gates and rooms have an observed state.

The graph carries the NAME of each state variable, never its value: the current values are given once, in the
CONTEXT line of the prompt. (A default value in the graph next to a different current value in the context would
contradict itself, e.g. workshop_machine=idle in the graph and workshop_machine=active in the context.) For the same
reason a state word written in a label, such as "Fire door FD-1 (open)", is removed from the label.
"""
import math
import re

CORRIDOR_KINDS = ("corridor", "aisle", "bridge", "lobby")
STATE_WORD = re.compile(r"\s*\((?:open|closed)\)", re.I)


def encode(ctx):
    topo, world = ctx.topo, ctx.world
    sp = {s["id"]: s for s in topo["spaces"]}
    name = {s: d["name"].replace("\n", " ") for s, d in sp.items()}
    acc = {s: ("restricted" if d["kind"] == "restricted" else "public" if d["kind"] in ("public", "lobby")
               else "normal") for s, d in sp.items()}
    state_of = {}
    for var, d in (ctx.rules.get("states") or {}).items():
        state_of.setdefault(d["about"], []).append(var)

    def tag(x):
        return f" [observed state: {', '.join(state_of[x])}]" if x in state_of else ""

    def dist(a, b):
        (x1, y1), (x2, y2) = world.xy[a], world.xy[b]
        return f"{math.hypot(x1 - x2, y1 - y2):.0f} m"

    corridors = [s for s in sp if sp[s]["kind"] in CORRIDOR_KINDS]
    rooms_on, links, room_room = {c: [] for c in corridors}, {c: [] for c in corridors}, []
    for d in topo["doors"] + topo["junctions"]:
        a, b = d["connects"]
        ca, cb = a in rooms_on, b in rooms_on
        if ca and cb:
            gate = f"{STATE_WORD.sub('', d.get('label') or 'gate')} " if d.get("can_close") else ""
            links[a].append(f"{b} via {gate}{d['id']}{tag(d['id'])}")
            links[b].append(f"{a} via {gate}{d['id']}{tag(d['id'])}")
        elif ca or cb:
            c, r = (a, b) if ca else (b, a)
            rooms_on[c].append(f"{r} {name[r]} ({acc[r]}, door {d['id']}){tag(r)}{tag(d['id'])}")
        else:
            room_room.append(f"{a} - {b} via {d['id']}{tag(d['id'])}")

    if "building" in state_of:
        building_states = f" [observed state: {', '.join(state_of['building'])}]"
    else:
        building_states = ""
    L = [f"Building graph (the robot is in {world.entrance}, {name.get(world.entrance, '')}){building_states}:"]
    for c in corridors:
        L.append(f"- {c} {name[c]} ({dist(world.entrance, c)} from the robot){tag(c)}:")
        L.append(f"    rooms: [{'; '.join(sorted(rooms_on[c])) or 'none'}]")
        L.append(f"    leads to: [{'; '.join(sorted(links[c])) or 'none'}]")
    if room_room:
        L.append("- doors between rooms: [" + "; ".join(sorted(room_room)) + "]")
    transit = ctx.rules.get("transit", [])
    L.append("Rooms the robot may cross on its way: " + (", ".join(transit) if transit else "none")
             + " (corridors can always be crossed; other rooms only as the destination).")
    return "\n".join(L)
