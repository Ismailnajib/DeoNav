"""Compile the clingo facts FROM the knowledge graph (env_X.ttl + deonav.ttl) with SPARQL.

The ontology is the single source of truth of the arbiter: build_kg.py writes the graph, validates it
with SHACL, and this module turns the graph (not the YAML) into env_X_facts.lp.
"""
import math
from pathlib import Path

from rdflib import Graph, Namespace

HERE = Path(__file__).resolve().parent
DN = Namespace("https://w3id.org/deonav/ont#")
PFX = "PREFIX dn: <https://w3id.org/deonav/ont#>\nPREFIX rdfs: <http://www.w3.org/2000/01/rdf-schema#>\n" \
      "PREFIX rdf: <http://www.w3.org/1999/02/22-rdf-syntax-ns#>\nPREFIX time: <http://www.w3.org/2006/time#>\n"
MOD = {"Prohibition": "f", "Permission": "p", "Obligation": "o"}
ACT = {"SpeedLimit": "speed_limit", "QuietMode": "quiet", "Announce": "announce", "YieldToAGV": "yield_agv",
       "Evacuate": "evacuate", "KeepRight": "keep_right"}
DAY = {"Monday": "Mon", "Tuesday": "Tue", "Wednesday": "Wed", "Thursday": "Thu", "Friday": "Fri",
       "Saturday": "Sat", "Sunday": "Sun"}


def loc(u):
    return str(u).split("#")[-1]


def q(s):
    return '"' + str(s) + '"'


def mins(t):
    h, m = str(t).split(":")[:2]
    return int(h) * 60 + int(m)


def facts_from_graph(key, ttl):
    g = Graph().parse(ttl)
    g.parse(HERE.parent / "DeoNav-Data" / "knowledge" / "ontology" / "deonav.ttl")
    S = lambda body: g.query(PFX + body)
    L = [f"% DeoNav facts for environment {key}, compiled from {Path(ttl).name} by SPARQL (kg_to_asp.py)"]
    for r in S("SELECT ?e ?x WHERE { ?b a dn:Building ; dn:entrance ?e ; dn:exit ?x }"):
        L.append(f"entrance({q(loc(r.e))}). exit({q(loc(r.x))}).")
    xy = {}
    for r in S("""SELECT ?s ?acc ?tr ?x ?y ?cls WHERE { ?s dn:accessLevel ?acc ; dn:allowsTransit ?tr ; dn:x ?x ; dn:y ?y ;
                  a ?cls . FILTER(?cls IN (dn:Room, dn:Corridor, dn:Lobby, dn:HubCorridor, dn:FactoryAisle)) }"""):
        sid = loc(r.s)
        xy[sid] = (float(r.x), float(r.y))
        L.append(f"space({q(sid)}). access({q(sid)},{loc(r.acc).lower()}).")
        if str(r.tr).lower() == "true":
            L.append(f"transit({q(sid)}).")
    conn = {}
    for r in S("SELECT ?c ?s ?x ?y WHERE { ?c dn:connects ?s ; dn:x ?x ; dn:y ?y }"):
        conn.setdefault(loc(r.c), (float(r.x), float(r.y), []))[2].append(loc(r.s))
    for cid, (cx, cy, ends) in sorted(conn.items()):
        for sid in ends:
            sx, sy = xy[sid]
            L.append(f"link({q(sid)},{q(cid)},{int(round(100 * math.hypot(sx - cx, sy - cy)))}).")
        L.append(f"conn({q(cid)}).")
    for r in S("SELECT ?r WHERE { ?r a dn:Role }"):
        L.append(f"role_def({q(loc(r.r))}).")
    for r in S("SELECT ?r ?p WHERE { ?r dn:subRoleOf ?p }"):
        L.append(f"sub_role({q(loc(r.r))},{q(loc(r.p))}).")
    for r in S("SELECT ?v ?d WHERE { ?v a dn:StateVariable ; dn:defaultValue ?d }"):
        L.append(f"default_state({q(loc(r.v).replace('state_', '', 1))},{q(r.d)}).")
    wid = 0
    for r in S("""SELECT ?n ?id ?cls ?lvl WHERE { ?n dn:normId ?id ; a ?cls ; dn:authority/dn:level ?lvl .
                  FILTER(?cls IN (dn:Prohibition, dn:Permission, dn:Obligation)) } ORDER BY ?id"""):
        n, nid = r.n, str(r.id)
        L.append(f"norm({q(nid)}). modality({q(nid)},{MOD[loc(r.cls)]}). level({q(nid)},{int(r.lvl)}).")
        L.append(" ".join(f"target({q(nid)},{q(loc(t))})." for t in sorted(g.objects(n, DN.covers), key=loc)))
        for role in sorted(g.objects(n, DN.appliesToRole), key=loc):
            L.append(f"applies_to({q(nid)},{q(loc(role))}).")
        for prop, pred in ((DN.during, "window"), (DN.exceptDuring, "except_window")):
            for w in sorted(g.objects(n, prop), key=loc):
                a, z = mins(g.value(w, DN.start)), mins(g.value(w, DN.end))
                days = sorted(DAY[loc(d)] for d in g.objects(w, DN.onDay))
                for pa, pz in ([(a, z)] if a < z else [(a, 1440), (0, z)]):
                    wid += 1
                    L.append(f"{pred}({q(nid)},{wid}). win({wid},{pa},{pz}).")
                    for d in days:
                        L.append(f"win_day({wid},{q(d)}).")
        for c in g.objects(n, DN.whenState):
            v = loc(g.value(c, DN.variable)).replace("state_", "", 1)
            L.append(f"when({q(nid)},{q(v)},{q(g.value(c, DN.value))}).")
        for o in sorted(g.objects(n, DN.overrides), key=loc):
            L.append(f"overrides({q(nid)},{q(str(g.value(o, DN.normId)))}).")
        act = g.value(n, DN.action)
        if act is not None:
            par = g.value(n, DN.parameter)
            L.append(f"action({q(nid)},{ACT[loc(act)]},{int(round(100 * float(par))) if par is not None else 0}).")
    return "\n".join(L) + "\n"


def canonical(text):
    """Fact set with window numbers replaced by their content, to compare two exports."""
    import re
    wins, days, uses = {}, {}, []
    for f in re.findall(r"[a-z_]+\([^.]*?\)\.", text):
        m = re.match(r"win\((\d+),(\d+),(\d+)\)\.", f)
        if m:
            wins[m.group(1)] = (m.group(2), m.group(3))
            continue
        m = re.match(r"win_day\((\d+),\"(\w+)\"\)\.", f)
        if m:
            days.setdefault(m.group(1), set()).add(m.group(2))
            continue
        uses.append(f)
    out = set()
    for f in uses:
        m = re.match(r"(window|except_window)\((\"[^\"]+\"),(\d+)\)\.", f)
        if m:
            w = m.group(3)
            out.add((m.group(1), m.group(2), wins[w], tuple(sorted(days.get(w, ())))))
        elif not f.startswith("kind("):
            out.add(f)
    return out
