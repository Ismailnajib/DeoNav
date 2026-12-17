"""Build the DeoNav knowledge graph of each environment.

    python3 build_kg.py            # S, M and C
    python3 build_kg.py C          # one environment

Inputs : topology/env_X_topology.json  (written by env2d/build.py)
         rules/rules_X.yaml            (rules you edit)
         deonav.ttl, shapes.ttl
Outputs: out/env_X.ttl        knowledge graph (TBox imported + ABox)
         out/env_X_facts.lp   clingo facts for the arbiter, compiled from env_X.ttl by SPARQL (kg_to_asp.py)
"""
import json
import math
import re
import sys
from pathlib import Path

import yaml
from rdflib import Graph, Literal, Namespace, URIRef
from rdflib.namespace import OWL, RDF, RDFS, XSD

HERE = Path(__file__).resolve().parent
KNOW = HERE.parent / "DeoNav-Data" / "knowledge"
TOPO = KNOW / "topology"
RULES = KNOW / "rules"
OUT = KNOW / "graphs"
OUT.mkdir(exist_ok=True)

DN = Namespace("https://w3id.org/deonav/ont#")
TIME = Namespace("http://www.w3.org/2006/time#")
DAYS = {"Mon": "Monday", "Tue": "Tuesday", "Wed": "Wednesday", "Thu": "Thursday",
        "Fri": "Friday", "Sat": "Saturday", "Sun": "Sunday"}
AUTH = {"safety": (DN.Safety, 3), "regulation": (DN.Regulation, 2), "request": (DN.Request, 1)}
MOD = {"prohibition": (DN.Prohibition, "f"), "permission": (DN.Permission, "p"),
       "obligation": (DN.Obligation, "o")}
ACTIONS = {"speed_limit": DN.SpeedLimit, "quiet": DN.QuietMode, "announce": DN.Announce,
           "yield_agv": DN.YieldToAGV, "evacuate": DN.Evacuate, "keep_right": DN.KeepRight}
SOURCES = {"lidar": DN.LiDAR, "schedule": DN.Schedule, "building_system": DN.BuildingSystem}
SPACE_CLASS = {"room": DN.Room, "restricted": DN.Room, "public": DN.Room, "corridor": DN.Corridor,
               "lobby": DN.Lobby, "bridge": DN.HubCorridor, "aisle": DN.FactoryAisle}
ACCESS = {"restricted": DN.Restricted, "public": DN.Public, "normal": DN.Normal}
CIRCULATION = {"corridor", "lobby", "bridge", "aisle"}

# Room types from the room name (first match wins). Add keywords here if you add room names.
ROOM_TYPES = [
    ("Restroom", "restroom"), ("ServerRoom", "server"), ("Kitchen", "kitchen"),
    ("Cafeteria", "cafeteria"), ("DiningRoom", "dining"), ("Lounge", "lounge"),
    ("LectureHall", "lecture hall"), ("Classroom", "classroom|seminar|exam"),
    ("Laboratory", "lab\\b|laboratory|lab$|quality lab"), ("Library", "library|study room"),
    ("MeetingRoom", "meeting|board room|conference"), ("Office", "office|registrar|it support|security"),
    ("Administration", "administration|finance|hr office|records|archive"),
    ("Reception", "reception"), ("Workshop", "workshop|maintenance|tool store"),
    ("Storage", "storage|store|warehouse|receiving|loading|shipping|packaging|electrical"),
    ("FactoryCell", "assembly|robot cell|control room|agv"), ("Gallery", "gallery"),
    ("FirstAid", "first-aid|first aid"), ("PrintRoom", "printing"), ("StaffRoom", "staff room"),
]


def room_type(name, kind):
    if kind in CIRCULATION:
        return None
    low = name.lower().replace("\n", " ")
    for t, pat in ROOM_TYPES:
        if re.search(pat, low):
            return t
    return "GenericRoom"


def minutes(hhmm):
    h, m = map(int, str(hhmm).split(":"))
    return h * 60 + m


class KGError(Exception):
    pass


def load(key):
    topo = json.loads((TOPO / f"env_{key}_topology.json").read_text())
    rules = yaml.safe_load((RULES / f"rules_{key}.yaml").read_text())
    return topo, rules


def resolve_target(tg, spaces, conns, zones, building_all):
    """Return the set of space/connection ids covered by a target selector."""
    sets = []
    if tg.get("building"):
        sets.append(set(building_all))
    if "spaces" in tg:
        sets.append(set(tg["spaces"]))
    if "connections" in tg:
        sets.append(set(tg["connections"]))
    if "room_types" in tg:
        sets.append({s for s, v in spaces.items() if v["room_type"] in tg["room_types"]})
    if "zones" in tg:
        sets.append({s for z in tg["zones"] for s in zones[z]})
    if "access" in tg:
        sets.append({s for s, v in spaces.items() if v["access"] in tg["access"]})
    if not sets:
        raise KGError("empty target")
    out = sets[0]
    for s in sets[1:]:
        out &= s
    return out


def check_refs(key, rules, spaces, conns, zones):
    errs = []
    roles = set(rules.get("roles", {}))
    states = rules.get("states", {})
    norm_ids = [n["id"] for n in rules["norms"]]
    if len(norm_ids) != len(set(norm_ids)):
        errs.append("duplicate norm ids")
    for r, v in rules.get("roles", {}).items():
        if v and v.get("sub_role_of") and v["sub_role_of"] not in roles:
            errs.append(f"role {r}: unknown parent {v['sub_role_of']}")
    for s in rules.get("transit", []):
        if s not in spaces:
            errs.append(f"transit: unknown space {s}")
    for v, d in states.items():
        if d["about"] not in spaces and d["about"] not in conns and d["about"] != "building":
            errs.append(f"state {v}: unknown 'about' {d['about']}")
        if str(d["default"]) not in map(str, d["values"]):
            errs.append(f"state {v}: default not in values")
    types = {v["room_type"] for v in spaces.values()}
    for n in rules["norms"]:
        nid, tg = n["id"], n.get("target", {})
        if n.get("type") not in MOD:
            errs.append(f"{nid}: type must be prohibition|permission|obligation")
        if n.get("authority") not in ("safety", "regulation"):
            errs.append(f"{nid}: authority must be safety|regulation")
        for s in tg.get("spaces", []):
            if s not in spaces:
                errs.append(f"{nid}: unknown space {s}")
        for c in tg.get("connections", []):
            if c not in conns:
                errs.append(f"{nid}: unknown connection {c}")
        for z in tg.get("zones", []):
            if z not in zones:
                errs.append(f"{nid}: unknown zone {z}")
        for t in tg.get("room_types", []):
            if t not in types:
                errs.append(f"{nid}: no room of type {t}")
        for r in n.get("roles", []):
            if r not in roles:
                errs.append(f"{nid}: unknown role {r}")
        for v, val in (n.get("when") or {}).items():
            if v not in states:
                errs.append(f"{nid}: unknown state {v}")
            elif str(val) not in map(str, states[v]["values"]):
                errs.append(f"{nid}: value {val} not allowed for {v}")
        for o in n.get("overrides", []):
            if o not in norm_ids:
                errs.append(f"{nid}: overrides unknown norm {o}")
        if n.get("type") == "obligation" and n.get("action") not in ACTIONS:
            errs.append(f"{nid}: obligation needs an action in {sorted(ACTIONS)}")
        if n.get("type") != "obligation" and "action" in n:
            errs.append(f"{nid}: only obligations have an action")
        for w in (n.get("during") or []) + (n.get("except") or []):
            for d in w.get("days", []):
                if d not in DAYS:
                    errs.append(f"{nid}: unknown day {d}")
    if errs:
        raise KGError(f"rules_{key}.yaml:\n  - " + "\n  - ".join(errs))


def build(key):
    topo, rules = load(key)
    EX = Namespace(f"https://w3id.org/deonav/env/{key}#")
    g = Graph()
    g.bind("dn", DN); g.bind("ex", EX); g.bind("time", TIME); g.bind("owl", OWL)
    onto = URIRef(f"https://w3id.org/deonav/env/{key}")
    g.add((onto, RDF.type, OWL.Ontology))
    g.add((onto, OWL.imports, URIRef("https://w3id.org/deonav/ont")))
    g.add((onto, RDFS.label, Literal(topo["title"])))

    def u(i):
        return EX[re.sub(r"[^A-Za-z0-9_\-]", "_", i)]

    # ---------------- spaces ----------------
    transit = set(rules.get("transit", []))
    spaces = {}
    for s in topo["spaces"]:
        kind = s["kind"]
        access = "restricted" if kind == "restricted" else "public" if kind in ("public", "lobby") else "normal"
        rt = s.get("room_type") or room_type(s["name"], kind)
        poly = s["polygon"]
        area = 0.5 * abs(sum(poly[i][0] * poly[i - 1][1] - poly[i - 1][0] * poly[i][1] for i in range(len(poly))))
        spaces[s["id"]] = dict(name=s["name"].replace("\n", " "), kind=kind, access=access, room_type=rt,
                               c=s["centroid"], transit=kind in CIRCULATION or s["id"] in transit)
        n = u(s["id"])
        g.add((n, RDF.type, SPACE_CLASS[kind]))
        g.add((n, RDFS.label, Literal(spaces[s["id"]]["name"])))
        g.add((n, DN.accessLevel, ACCESS[access]))
        g.add((n, DN.allowsTransit, Literal(spaces[s["id"]]["transit"])))
        g.add((n, DN.x, Literal(round(s["centroid"][0], 2), datatype=XSD.decimal)))
        g.add((n, DN.y, Literal(round(s["centroid"][1], 2), datatype=XSD.decimal)))
        g.add((n, DN.area, Literal(round(area, 2), datatype=XSD.decimal)))
        wkt = "POLYGON((" + ", ".join(f"{p[0]} {p[1]}" for p in poly + [poly[0]]) + "))"
        g.add((n, DN.polygonWKT, Literal(wkt)))
        if rt:
            t = DN[rt]
            g.add((t, RDF.type, DN.RoomType))
            g.add((n, DN.hasRoomType, t))
    # ---------------- connections ----------------
    conns = {}
    for d in topo["doors"]:
        conns[d["id"]] = dict(a=d["connects"][0], b=d["connects"][1], c=d["center"], cls=DN.Door, label=None)
    for j in topo["junctions"]:
        cls = DN.Gate if j["can_close"] else DN.Opening
        if j.get("kind") == "blockable":
            cls = DN.BlockablePassage
        elif j.get("label") and "fire" in j["label"].lower():
            cls = DN.FireDoor
        conns[j["id"]] = dict(a=j["connects"][0], b=j["connects"][1], c=j["center"], cls=cls,
                              label=j.get("label"))
    for cid, c in conns.items():
        n = u(cid)
        g.add((n, RDF.type, c["cls"]))
        g.add((n, DN.connects, u(c["a"])))
        g.add((n, DN.connects, u(c["b"])))
        g.add((n, DN.x, Literal(round(c["c"][0], 2), datatype=XSD.decimal)))
        g.add((n, DN.y, Literal(round(c["c"][1], 2), datatype=XSD.decimal)))
        g.add((n, RDFS.label, Literal(c["label"] or f"{c['a']} - {c['b']}")))
    # ---------------- building, zones ----------------
    b = u(rules["building"])
    g.add((b, RDF.type, DN.Building))

    def space_at(pt):
        x, y = pt[0], pt[1]
        for s in topo["spaces"]:
            xs = [p[0] for p in s["polygon"]]; ys = [p[1] for p in s["polygon"]]
            if min(xs) - 1 <= x <= max(xs) + 1 and min(ys) <= y <= max(ys):
                return s["id"]
        raise KGError("no space at entrance/exit")
    entrance, exit_ = space_at(topo["entrance"]), space_at(topo["exit"])
    g.add((b, DN.entrance, u(entrance)))
    g.add((b, DN.exit, u(exit_)))
    for sid in spaces:
        g.add((u(sid), DN.inBuilding, b))
    zones = {}
    for z, zd in (rules.get("zones") or {}).items():
        zones[z] = [s for s in spaces if re.match(zd["pattern"], s)]
        zn = u(z)
        g.add((zn, RDF.type, DN.Zone))
        for s in zones[z]:
            g.add((u(s), DN.inZone, zn))
    check_refs(key, rules, spaces, conns, zones)
    for o in topo.get("obstacles", []):
        on = u(o["id"])
        g.add((on, RDF.type, DN.CorridorObstacle))
        g.add((on, RDFS.label, Literal(o["label"])))
        g.add((on, DN.objectCategory, Literal(o["category"])))
        g.add((on, DN.locatedIn, u(o["corridor"])))
        g.add((on, DN.x, Literal(o["x"], datatype=XSD.decimal)))
        g.add((on, DN.y, Literal(o["y"], datatype=XSD.decimal)))
    for o in topo.get("objects", []):
        on = u(o["id"])
        g.add((on, RDF.type, DN.Object))
        g.add((on, DN.objectCategory, Literal(o["category"])))
        g.add((on, DN.locatedIn, u(o["room"])))
        g.add((on, DN.x, Literal(o["x"], datatype=XSD.decimal)))
        g.add((on, DN.y, Literal(o["y"], datatype=XSD.decimal)))
    # ---------------- roles, states ----------------
    for r, v in rules["roles"].items():
        g.add((u(r), RDF.type, DN.Role))
        if v and v.get("sub_role_of"):
            g.add((u(r), DN.subRoleOf, u(v["sub_role_of"])))
    for v, d in rules.get("states", {}).items():
        n = u("state_" + v)
        g.add((n, RDF.type, DN.StateVariable))
        g.add((n, DN.about, b if d["about"] == "building" else u(d["about"])))
        for val in d["values"]:
            g.add((n, DN.allowedValue, Literal(str(val))))
        g.add((n, DN.defaultValue, Literal(str(d["default"]))))
        g.add((n, DN.source, SOURCES[d["source"]]))
        if d.get("text"):
            g.add((n, RDFS.comment, Literal(d["text"])))
    # ---------------- norms ----------------
    building_all = list(spaces) + list(conns)
    resolved = {}
    for nrm in rules["norms"]:
        nid = nrm["id"]
        n = u(nid)
        cls, _ = MOD[nrm["type"]]
        g.add((n, RDF.type, cls))
        g.add((n, DN.normId, Literal(nid)))
        g.add((n, DN.normText, Literal(nrm["text"])))
        g.add((n, DN.authority, AUTH[nrm["authority"]][0]))
        tg = nrm["target"]
        for s in tg.get("spaces", []):
            g.add((n, DN.onSpace, u(s)))
        for c in tg.get("connections", []):
            g.add((n, DN.onConnection, u(c)))
        for t in tg.get("room_types", []):
            g.add((n, DN.onRoomType, DN[t]))
        for z in tg.get("zones", []):
            g.add((n, DN.onZone, u(z)))
        for a in tg.get("access", []):
            g.add((n, DN.onAccessLevel, ACCESS[a]))
        if tg.get("building"):
            g.add((n, DN.onBuilding, b))
        cov = resolve_target(tg, spaces, conns, zones, building_all)
        if not cov:
            raise KGError(f"{nid}: target resolves to nothing")
        resolved[nid] = sorted(cov)
        for e in cov:
            g.add((n, DN.covers, u(e)))
        for r in nrm.get("roles", []):
            g.add((n, DN.appliesToRole, u(r)))
        for prop, key2 in ((DN.during, "during"), (DN.exceptDuring, "except")):
            for i, w in enumerate(nrm.get(key2) or []):
                wn = u(f"{nid}_{key2}_{i}")
                g.add((wn, RDF.type, DN.TimeWindow))
                g.add((wn, DN.start, Literal(f"{w['from']}:00", datatype=XSD.time)))
                g.add((wn, DN.end, Literal(f"{w['to']}:00", datatype=XSD.time)))
                for d in w.get("days", []):
                    g.add((wn, DN.onDay, TIME[DAYS[d]]))
                g.add((n, prop, wn))
        for i, (v, val) in enumerate((nrm.get("when") or {}).items()):
            cn = u(f"{nid}_cond_{i}")
            g.add((cn, RDF.type, DN.StateCondition))
            g.add((cn, DN.variable, u("state_" + v)))
            g.add((cn, DN.value, Literal(str(val))))
            g.add((n, DN.whenState, cn))
        for o in nrm.get("overrides", []):
            g.add((n, DN.overrides, u(o)))
        if nrm["type"] == "obligation":
            g.add((n, DN.action, ACTIONS[nrm["action"]]))
            if "value" in nrm:
                g.add((n, DN.parameter, Literal(nrm["value"], datatype=XSD.decimal)))
    ttl = OUT / f"env_{key}.ttl"
    g.serialize(ttl, format="turtle")
    # the arbiter's facts are compiled FROM the graph (SPARQL); the direct export is only a cross-check
    import kg_to_asp
    lp = export_asp(key, rules, spaces, conns, resolved, entrance, exit_)
    direct = lp.read_text()
    from_graph = kg_to_asp.facts_from_graph(key, ttl)
    strip = lambda fs: {f for f in fs if not str(f).startswith("link(")}
    if strip(kg_to_asp.canonical(direct)) != strip(kg_to_asp.canonical(from_graph)):
        raise KGError(f"{key}: facts compiled from the graph differ from the rules files")
    lp.write_text(from_graph)
    return g, ttl, lp, dict(spaces=len(spaces), connections=len(conns), norms=len(rules["norms"]),
                            roles=len(rules["roles"]), states=len(rules.get("states", {})), triples=len(g))


def q(s):
    return '"' + str(s) + '"'


def export_asp(key, rules, spaces, conns, resolved, entrance, exit_):
    L = [f"% DeoNav facts for environment {key} (generated by build_kg.py; do not edit)",
         f"entrance({q(entrance)}). exit({q(exit_)})."]
    for s, v in spaces.items():
        L.append(f"space({q(s)}). kind({q(s)},{v['kind']}). access({q(s)},{v['access']}).")
        if v["transit"]:
            L.append(f"transit({q(s)}).")
    for cid, c in conns.items():
        for side in ("a", "b"):
            sx, sy = spaces[c[side]]["c"]
            dist = int(round(100 * math.hypot(sx - c["c"][0], sy - c["c"][1])))
            L.append(f"link({q(c[side])},{q(cid)},{dist}).")
        L.append(f"conn({q(cid)}).")
    for r, v in rules["roles"].items():
        L.append(f"role_def({q(r)}).")
        if v and v.get("sub_role_of"):
            L.append(f"sub_role({q(r)},{q(v['sub_role_of'])}).")
    for v, d in rules.get("states", {}).items():
        L.append(f"default_state({q(v)},{q(d['default'])}).")
    wid = 0
    for n in rules["norms"]:
        nid = n["id"]
        L.append(f"norm({q(nid)}). modality({q(nid)},{MOD[n['type']][1]}). level({q(nid)},{AUTH[n['authority']][1]}).")
        L.append(" ".join(f"target({q(nid)},{q(e)})." for e in resolved[nid]))
        for r in n.get("roles", []):
            L.append(f"applies_to({q(nid)},{q(r)}).")
        for kind, pred in (("during", "window"), ("except", "except_window")):
            for w in n.get(kind) or []:
                a, z = minutes(w["from"]), minutes(w["to"])
                parts = [(a, z)] if a < z else [(a, 1440), (0, z)]
                for (pa, pz) in parts:
                    wid += 1
                    L.append(f"{pred}({q(nid)},{wid}). win({wid},{pa},{pz}).")
                    for d in w.get("days", []):
                        L.append(f"win_day({wid},{q(d)}).")
        for v, val in (n.get("when") or {}).items():
            L.append(f"when({q(nid)},{q(v)},{q(val)}).")
        for o in n.get("overrides", []):
            L.append(f"overrides({q(nid)},{q(o)}).")
        if n["type"] == "obligation":
            L.append(f"action({q(nid)},{n['action']},{int(round(100 * float(n.get('value', 0))))}).")
    p = OUT / f"env_{key}_facts.lp"
    p.write_text("\n".join(L) + "\n")
    return p


def validate_shacl(g):
    from pyshacl import validate
    tbox = Graph().parse(KNOW / "ontology" / "deonav.ttl")
    shapes = Graph().parse(KNOW / "ontology" / "shapes.ttl")
    conforms, _, text = validate(g + tbox, shacl_graph=shapes, inference="rdfs", advanced=True)
    return conforms, text


if __name__ == "__main__":
    keys = sys.argv[1:] or ["S", "M", "C"]
    for k in keys:
        try:
            g, ttl, lp, stats = build(k)
        except KGError as e:
            print(f"[{k}] ERROR {e}")
            sys.exit(1)
        ok, text = validate_shacl(g)
        print(f"[{k}] {ttl.name}, {lp.name}: {stats} SHACL={'OK' if ok else 'FAIL'}")
        if not ok:
            print(text)
            sys.exit(1)
