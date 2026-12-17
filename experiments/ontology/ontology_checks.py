"""Checks of the DeoNav ontology and building graphs (offline, read only, no API call).

1. Size: classes, properties, axioms of deonav.ttl; triples of each building graph.
2. Consistency: OWL 2 RL closure (owlrl) of the ontology with each building graph, plus errors added on purpose to
   check that the reasoner reports them; and the same graph errors checked with SHACL (complementarity).
3. Source agreement: the map (JSON) and rules (YAML) files that some components read directly hold the same spaces,
   names, connections, access levels and rule texts as the graph.
4. Competency questions: each SPARQL answer is compared with an answer computed from the source files without the
   graph. The questions were written after the ontology was built.

    python3 ontology_checks.py [--kg PATH_TO_kg]
Writes ontology_checks.json, competency_questions.csv and graph_errors.csv next to this script.
"""
import argparse
import csv
import json
import re
from pathlib import Path

import owlrl
import yaml
from pyshacl import validate
from rdflib import Graph, Literal, Namespace, OWL, RDF, RDFS, URIRef

HERE = Path(__file__).resolve().parent
ONTOUT = HERE.parents[1] / "DeoNav-Data" / "results" / "experiments" / "ontology"
DN = Namespace("https://w3id.org/deonav/ont#")
PFX = "PREFIX dn: <https://w3id.org/deonav/ont#>\nPREFIX rdfs: <http://www.w3.org/2000/01/rdf-schema#>\n"
CIRC = {"corridor", "lobby", "bridge", "aisle"}


def loc(x):
    return str(x).split("#")[-1]


def rl_errors(g):
    g2 = Graph()
    for t in g:
        g2.add(t)
    owlrl.DeductiveClosure(owlrl.OWLRL_Semantics, axiomatic_triples=False, datatype_axioms=False).expand(g2)
    return [str(o) for _, p, o in g2 if "error" in str(p).lower()], g2


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kg", default=str(HERE.parents[1] / "kg"))
    kg = Path(ap.parse_args().kg)
    kn = kg.parent / "DeoNav-Data" / "knowledge"
    tbox = Graph().parse(kn / "ontology" / "deonav.ttl")
    shapes = Graph().parse(kn / "ontology" / "shapes.ttl")
    G, Y, T = {}, {}, {}
    for k in "SMC":
        G[k] = Graph().parse(kn / "graphs" / f"env_{k}.ttl")
        Y[k] = yaml.safe_load((kn / "rules" / f"rules_{k}.yaml").read_text())
        T[k] = json.loads((kn / "topology" / f"env_{k}_topology.json").read_text())
    rep = {}

    # 1 ---------------------------------------------------------------- size
    n = lambda c: len(set(tbox.subjects(RDF.type, c)))
    rep["ontology"] = dict(triples=len(tbox), classes=n(OWL.Class), object_properties=n(OWL.ObjectProperty),
                           datatype_properties=n(OWL.DatatypeProperty), transitive=n(OWL.TransitiveProperty),
                           symmetric=n(OWL.SymmetricProperty), functional=n(OWL.FunctionalProperty),
                           disjointness=n(OWL.AllDisjointClasses),
                           property_chains=len(list(tbox.triples((None, OWL.propertyChainAxiom, None)))),
                           restrictions=n(OWL.Restriction), subclass=len(list(tbox.triples((None, RDFS.subClassOf, None)))))

    # 2 ---------------------------------------------------------------- consistency
    rep["owl_rl"] = {}
    for k in "SMC":
        err, cl = rl_errors(G[k] + tbox)
        adj = set(cl.subject_objects(DN.adjacentTo))
        rep["owl_rl"][k] = dict(errors=len(err), input_triples=len(G[k] + tbox), closure_triples=len(cl),
                                adjacent_pairs=len(adj), self_adjacent=sum(a == b for a, b in adj),
                                spaces=len(T[k]["spaces"]))

    def shacl(g):
        ok, _, _ = validate(g + tbox, shacl_graph=shapes, inference="rdfs", advanced=True)
        return not ok
    rows = []
    for k in "SMC":
        EX = Namespace(f"https://w3id.org/deonav/env/{k}#")
        norms = sorted(G[k].subjects(DN.normId, None))
        types = {m: next(c for c in G[k].objects(m, RDF.type) if c in (DN.Prohibition, DN.Permission, DN.Obligation))
                 for m in norms}
        rooms = sorted(G[k].subjects(RDF.type, DN.Room))
        conns = sorted(set(G[k].subjects(DN.connects, None)))
        conds = sorted(G[k].subjects(RDF.type, DN.StateCondition))
        other = lambda m: DN.Permission if types[m] == DN.Prohibition else DN.Prohibition
        lev = {DN.Safety: DN.Regulation, DN.Regulation: DN.Safety}
        # one representative site per error class and building: the first in alphabetical order
        m, r, c, d = norms[0], rooms[0], conns[0], conds[0]
        edits = [
            ("rule with two types (e.g. prohibition and permission)", [(m, RDF.type, other(m))], []),
            ("space that is both a room and a corridor", [(r, RDF.type, DN.Corridor)], []),
            ("rule with two authorities", [(m, DN.authority, lev[G[k].value(m, DN.authority)])], []),
            ("rule without an authority", [], [(m, DN.authority, None)]),
            ("rule without a text", [], [(m, DN.normText, None)]),
            ("rule that covers nothing", [], [(m, DN.covers, None)]),
            ("space without an access level", [], [(r, DN.accessLevel, None)]),
            ("connection with three ends", [(c, DN.connects, next(x for x in rooms if (c, DN.connects, x) not in G[k]))], []),
            ("state condition with an illegal value", [(d, DN.value, Literal("no_value"))], [(d, DN.value, None)]),
        ]
        for name, add, rem in edits:
            g = Graph()
            for t in G[k]:
                g.add(t)
            for t in rem:
                g.remove(t)
            for t in add:
                g.add(t)
            err, _ = rl_errors(g + tbox)
            rows.append(dict(env=k, error=name, owl_rl="found" if err else "not found",
                             shacl="found" if shacl(g) else "not found"))
        rows.append(dict(env=k, error="unmodified graph (control)", owl_rl="found" if rl_errors(G[k] + tbox)[0] else
                         "not found", shacl="found" if shacl(G[k]) else "not found"))
    with open(ONTOUT / "graph_errors.csv", "w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0])); w.writeheader(); w.writerows(rows)
    rep["graph_errors"] = rows

    # 3 ---------------------------------------------------------------- source agreement
    rep["agreement"] = {}
    for k in "SMC":
        g, t, y = G[k], T[k], Y[k]
        sp_g = {loc(s): str(g.value(s, RDFS.label)) for s in g.subjects(DN.allowsTransit, None)}
        sp_t = {s["id"]: s["name"].replace("\n", " ") for s in t["spaces"]}
        acc_g = {loc(s): loc(g.value(s, DN.accessLevel)).lower() for s in g.subjects(DN.allowsTransit, None)}
        acc_t = {s["id"]: "restricted" if s["kind"] == "restricted" else
                 "public" if s["kind"] in ("public", "lobby") else "normal" for s in t["spaces"]}
        co_g = {}
        for c, s in g.subject_objects(DN.connects):
            co_g.setdefault(loc(c), set()).add(loc(s))
        co_t = {d["id"]: set(d["connects"]) for d in t["doors"] + t["junctions"]}
        tx_g = {str(g.value(m, DN.normId)): str(g.value(m, DN.normText)) for m in g.subjects(DN.normId, None)}
        tx_y = {m["id"]: m["text"] for m in y["norms"]}
        rep["agreement"][k] = dict(spaces_and_names=sp_g == sp_t, access_levels=acc_g == acc_t,
                                   connections=co_g == co_t, rule_texts=tx_g == tx_y,
                                   n_spaces=len(sp_t), n_connections=len(co_t), n_rules=len(tx_y))

    # 4 ---------------------------------------------------------------- competency questions
    def zone(k, z):
        return {s["id"] for s in T[k]["spaces"] if re.match(Y[k]["zones"][z]["pattern"], s["id"])}

    def cover(k, nm):
        """Target of a rule computed from the source files only."""
        tg, sets = nm["target"], []
        if tg.get("building"):
            sets.append({s["id"] for s in T[k]["spaces"]} | {d["id"] for d in T[k]["doors"] + T[k]["junctions"]})
        if "spaces" in tg: sets.append(set(tg["spaces"]))
        if "connections" in tg: sets.append(set(tg["connections"]))
        if "zones" in tg: sets.append(set().union(*(zone(k, z) for z in tg["zones"])))
        if "access" in tg: sets.append({s["id"] for s in T[k]["spaces"] if ("restricted" if s["kind"] == "restricted" else
                                        "public" if s["kind"] in ("public", "lobby") else "normal") in tg["access"]})
        if "room_types" in tg:
            pat = {"Restroom": "restroom"}
            sets.append({s["id"] for s in T[k]["spaces"] if s["kind"] not in CIRC and
                         any(re.search(pat[x], s["name"].lower()) for x in tg["room_types"])})
        return set.intersection(*sets)

    def parents(k, r):
        out = {r}
        while (Y[k]["roles"].get(r) or {}).get("sub_role_of"):
            r = Y[k]["roles"][r]["sub_role_of"]; out.add(r)
        return out
    PLACE = {"S": "S-11", "M": "M-13", "C": "F-03"}
    ROLE = {"S": "Staff", "M": "Admin", "C": "TrainedOperator"}
    cq = []

    def ask(i, question, query, expected, show):
        for k in "SMC":
            got = {tuple(str(v) if isinstance(v, Literal) else loc(v) for v in r)
                   for r in (G[k] + tbox).query(PFX + query(k))}
            exp = expected(k)
            cq.append(dict(id=i, question=question, env=k, answers=len(got), expected=len(exp), match=got == exp,
                           example=show(k, got)))

    ask("CQ1", "Which rules apply to a given place, with their type and authority?",
        lambda k: f"""SELECT ?id ?t ?a WHERE {{ ?n dn:covers <https://w3id.org/deonav/env/{k}#{PLACE[k]}> ; dn:normId ?id ;
                      a ?t ; dn:authority ?a . FILTER(?t IN (dn:Prohibition, dn:Permission, dn:Obligation)) }}""",
        lambda k: {(m["id"], m["type"].capitalize(), m["authority"].capitalize()) for m in Y[k]["norms"]
                   if PLACE[k] in cover(k, m)},
        lambda k, g: f"{PLACE[k]}: " + ", ".join(sorted(x[0] for x in g)))
    ask("CQ2", "Which gates and passages can be closed, which rules close them, and does a state or a schedule trigger it?",
        lambda k: """SELECT ?c ?id ?trig WHERE { ?c a ?cls . FILTER(?cls IN (dn:Gate, dn:FireDoor, dn:BlockablePassage))
                     ?n dn:onConnection ?c ; a dn:Prohibition ; dn:normId ?id .
                     BIND(IF(EXISTS { ?n dn:whenState ?w }, "state", "schedule") AS ?trig) }""",
        lambda k: {(c, m["id"], "state" if m.get("when") else "schedule") for m in Y[k]["norms"]
                   if m["type"] == "prohibition" for c in m["target"].get("connections", [])},
        lambda k, g: f"{len({x[0] for x in g})} gates or passages, {len(g)} closing rules")
    ask("CQ3", "Which rules are exceptions to which rules, directly or through other exceptions?",
        lambda k: """SELECT ?a ?b WHERE { ?x dn:overrides+ ?y . ?x dn:normId ?a . ?y dn:normId ?b }""",
        lambda k: (lambda E: (lambda f: f(f, set(E)))(
            lambda f, S: S if S | {(a, d) for a, b in S for c, d in E if b == c} == S
            else f(f, S | {(a, d) for a, b in S for c, d in E if b == c})))(
                {(m["id"], o) for m in Y[k]["norms"] for o in m.get("overrides", [])}),
        lambda k, g: f"{len(g)} pairs")
    ask("CQ4", "Which rules are addressed to a role, directly or through one of its parent roles?",
        lambda k: f"""SELECT ?id WHERE {{ <https://w3id.org/deonav/env/{k}#{ROLE[k]}> dn:subRoleOf* ?r .
                      ?n dn:appliesToRole ?r ; dn:normId ?id }}""",
        lambda k: {(m["id"],) for m in Y[k]["norms"] if set(m.get("roles", [])) & parents(k, ROLE[k])},
        lambda k, g: f"{ROLE[k]}: " + ", ".join(sorted(x[0] for x in g)))
    ask("CQ5", "Which rules depend on a state observed by the LiDAR, and with which value?",
        lambda k: """SELECT ?id ?v ?x WHERE { ?n dn:whenState ?c ; dn:normId ?id . ?c dn:variable ?v ; dn:value ?x .
                     ?v dn:source dn:LiDAR }""",
        lambda k: {(m["id"], "state_" + v, str(x)) for m in Y[k]["norms"] for v, x in (m.get("when") or {}).items()
                   if Y[k]["states"][v]["source"] == "lidar"},
        lambda k, g: f"{len(g)} rules")
    ask("CQ6", "Which restricted rooms are opened to a role by a permission declared as an exception?",
        lambda k: """SELECT DISTINCT ?s ?id ?r WHERE { ?s dn:accessLevel dn:Restricted . ?n a dn:Permission ; dn:covers ?s ;
                     dn:normId ?id ; dn:appliesToRole ?r ; dn:overrides ?p . ?p dn:covers ?s }""",
        lambda k: {(s, m["id"], r) for m in Y[k]["norms"] if m["type"] == "permission" and m.get("overrides")
                   for s in cover(k, m) for r in m.get("roles", [])
                   if any(q["id"] == s and q["kind"] == "restricted" for q in T[k]["spaces"])
                   and any(s in cover(k, q) for q in Y[k]["norms"] if q["id"] in m["overrides"])},
        lambda k, g: ", ".join(sorted({x[0] for x in g})) or "none")
    with open(ONTOUT / "competency_questions.csv", "w", newline="") as f:
        w = csv.DictWriter(f, list(cq[0])); w.writeheader(); w.writerows(cq)
    rep["competency"] = dict(questions=len({c["id"] for c in cq}), runs=len(cq), matches=sum(c["match"] for c in cq))
    (ONTOUT / "ontology_checks.json").write_text(json.dumps(rep, indent=1))

    print(json.dumps({a: rep[a] for a in ("ontology", "owl_rl", "agreement", "competency")}, indent=1))
    for c in cq:
        print(c["id"], c["env"], c["answers"], c["expected"], c["match"], "|", c["example"][:110])
    for r in rows:
        print(r)


if __name__ == "__main__":
    main()
