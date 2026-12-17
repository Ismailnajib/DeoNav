"""Knowledge-based prompt elaboration for DeoNav, in the manner of Onto-LLM-TAMP.

Onto-LLM-TAMP (Ud Din et al., Robotics and Autonomous Systems 200, 2026, doi:10.1016/j.robot.2026.105404;
code https://github.com/Muhayyuddin/llm-tamp, MIT) tags the objects named in the user's sentence, queries an
RDF ontology with SPARQL (rdflib) for their classes and the rules attached to them, and writes the result as
text that elaborates the LLM prompt. The LLM then produces the symbolic plan.

Here the same three steps run on the DeoNav knowledge graph (kg/deonav.ttl + kg/out/env_<X>.ttl):
  1. semantic tagging: places whose rdfs:label shares content words with the instruction (the original used
     spaCy noun extraction; label matching keeps the step deterministic and dependency-free),
  2. SPARQL retrieval: classes of those places, super-roles of the authenticated role, the norms that cover
     those places, the norms that cover corridors, gates and passages (the route), and the state variables
     those norms depend on,
  3. textualisation of the retrieved facts.

The reasoner returns FACTS ONLY. It does not evaluate time windows, states, role applicability or conflicts:
that is the arbiter's job in DeoNav, and here it is left to the LLM. This is what makes the baseline a test of
"ontology as LLM context" against "ontology feeding a symbolic arbiter".
"""
import re
from pathlib import Path

from rdflib import Graph, Namespace, RDF, RDFS

KG = Path(__file__).resolve().parents[3]          # .../kg
DN = Namespace("https://w3id.org/deonav/ont#")

STOP = {"the", "a", "an", "to", "of", "and", "or", "in", "on", "at", "for", "me", "my", "i", "please", "go",
        "take", "bring", "this", "that", "these", "those", "there", "where", "is", "it", "but", "with", "without",
        "using", "use", "via", "through", "by", "from", "am", "are", "be", "need", "want", "can", "you", "your",
        "do", "don", "not", "avoid", "deliver", "papers", "package", "need", "some", "find"}
GENERIC = {"room", "rooms", "area", "part", "corridor", "office", "hall", "zone", "lab", "labs", "link", "wing",
           "north", "south", "east", "west", "main", "small", "big", "new", "old"}
DAYS = {"Monday": "Mon", "Tuesday": "Tue", "Wednesday": "Wed", "Thursday": "Thu", "Friday": "Fri",
        "Saturday": "Sat", "Sunday": "Sun"}


def _words(text):
    return [w for w in re.findall(r"[a-z0-9]+", text.lower()) if w not in STOP and len(w) > 1]


def _local(uri):
    return str(uri).split("#")[-1]


class OntologyReasoner:
    def __init__(self, key):
        self.key = key
        self.g = Graph()
        self.g.parse(KG.parent / "DeoNav-Data" / "knowledge" / "ontology" / "deonav.ttl")
        self.g.parse(KG.parent / "DeoNav-Data" / "knowledge" / "graphs" / f"env_{key}.ttl")
        self.EX = Namespace(f"https://w3id.org/deonav/env/{key}#")
        self.g.bind("dn", DN)
        self.g.bind("ex", self.EX)
        self._norm_cache = {}

    # ------------------------------------------------------------ 1. semantic tagging
    def tag_places(self, instruction, spaces):
        """Places named in the instruction: explicit ids, or labels that share content words with it."""
        text = instruction
        ids = [s for s in spaces if re.search(rf"\b{re.escape(s)}\b", text)]
        words = set(_words(text))
        scored = []
        for s, label in self.g.subject_objects(RDFS.label):
            sid = _local(s)
            if sid not in spaces:
                continue
            lw = set(_words(str(label)))
            shared = lw & words
            specific = shared - GENERIC
            if not specific:
                continue
            score = len(specific) + 0.25 * len(shared & GENERIC) - 0.05 * len(lw - words)
            scored.append((score, sid))
        # every place that shares a specific (non-generic) word with the sentence, best first, at most 8
        ids += [sid for _, sid in sorted(scored, key=lambda x: -x[0])[:8]]
        return sorted(set(ids))

    # ------------------------------------------------------------ 2. SPARQL retrieval
    def place_facts(self, sid):
        q = """SELECT ?label ?cls ?rt ?acc ?zone ?transit WHERE {
                 ?s rdfs:label ?label ; a ?cls .
                 OPTIONAL { ?s dn:hasRoomType ?rt }  OPTIONAL { ?s dn:accessLevel ?acc }
                 OPTIONAL { ?s dn:inZone ?zone }     OPTIONAL { ?s dn:allowsTransit ?transit } }"""
        rows = list(self.g.query(q, initBindings={"s": self.EX[sid]}))
        if not rows:
            return f"{sid}"
        r = rows[0]
        bits = [_local(r.cls)]
        if r.rt is not None:
            bits.append(f"room type {_local(r.rt)}")
        if r.acc is not None:
            bits.append(f"access {_local(r.acc)}")
        zones = sorted({_local(x.zone) for x in rows if x.zone is not None})
        if zones:
            bits.append("zone " + ", ".join(zones))
        if r.transit is not None:
            bits.append("may be crossed" if str(r.transit).lower() == "true" else "not crossed unless it is the goal")
        return f"{sid} ({r.label}) [{'; '.join(bits)}]"

    def super_roles(self, role):
        q = "SELECT ?sup WHERE { ?r dn:subRoleOf+ ?sup }"
        return sorted(_local(x.sup) for x in self.g.query(q, initBindings={"r": self.EX[role]}))

    def norms_covering(self, targets):
        """Norm ids whose dn:covers includes one of the targets (rdflib SPARQL, VALUES block)."""
        if not targets:
            return []
        vals = " ".join(f"ex:{t}" for t in targets)
        q = f"""SELECT DISTINCT ?id WHERE {{ VALUES ?t {{ {vals} }} ?n dn:covers ?t ; dn:normId ?id . }}"""
        return sorted(str(x.id) for x in self.g.query(q))

    def route_norms(self):
        """Norms on corridors, gates, doors and passages, and building-wide evacuation."""
        q = """SELECT DISTINCT ?id WHERE {
                 ?n dn:normId ?id .
                 { ?n dn:onConnection ?c } UNION
                 { ?n dn:covers ?c . ?c a dn:Corridor } UNION
                 { ?n dn:covers ?c . ?c dn:allowsTransit true . ?c a dn:Room } UNION
                 { ?n dn:action dn:Evacuate } }"""
        return sorted(str(x.id) for x in self.g.query(q))

    def norm(self, nid):
        if nid in self._norm_cache:
            return self._norm_cache[nid]
        q = """SELECT ?n ?type ?auth ?text WHERE { ?n dn:normId ?id ; a ?type ; dn:authority ?auth ;
                                                    dn:normText ?text . }"""
        from rdflib import Literal
        rows = [r for r in self.g.query(q, initBindings={"id": Literal(nid)})
                if _local(r.type) in ("Prohibition", "Permission", "Obligation")]
        if not rows:
            return None
        n, typ, auth, text = rows[0].n, _local(rows[0].type), _local(rows[0].auth), str(rows[0].text)
        roles = sorted(_local(o) for o in self.g.objects(n, DN.appliesToRole))
        covers = sorted(_local(o) for o in self.g.objects(n, DN.covers))
        building = any(True for _ in self.g.objects(n, DN.onBuilding))
        over = sorted(_local(o) for o in self.g.objects(n, DN.overrides))
        action = [_local(o) for o in self.g.objects(n, DN.action)]

        def windows(pred):
            out = []
            for w in self.g.objects(n, pred):
                st, en = self.g.value(w, DN.start), self.g.value(w, DN.end)
                days = sorted((DAYS.get(_local(d), _local(d)) for d in self.g.objects(w, DN.onDay)),
                              key=lambda d: list(DAYS.values()).index(d) if d in DAYS.values() else 9)
                out.append(f"{str(st)[:5]}-{str(en)[:5]}" + (f" {'/'.join(days)}" if days else ""))
            return out
        conds = []
        for c in self.g.objects(n, DN.whenState):
            var, val = self.g.value(c, DN.variable), self.g.value(c, DN.value)
            conds.append((_local(var).replace("state_", ""), str(val)))
        d = dict(id=nid, type=typ, authority=auth.lower(), text=text, roles=roles, covers=covers, building=building,
                 overrides=over, action=action, during=windows(DN.during), except_=windows(DN.exceptDuring),
                 when=conds)
        self._norm_cache[nid] = d
        return d

    def state_facts(self, names, observed):
        out = []
        for v in self.g.subjects(RDF.type, DN.StateVariable):
            name = _local(v).replace("state_", "")
            if name not in names:
                continue
            about = self.g.value(v, DN.about)
            comment = self.g.value(v, RDFS.comment)
            default = self.g.value(v, DN.defaultValue)
            now = observed.get(name, str(default))
            out.append(f"{name} = {now} (about {_local(about) if about is not None else 'building'}"
                       + (f": {comment}" if comment else "") + ")")
        return sorted(out)

    # ------------------------------------------------------------ 3. textualisation
    @staticmethod
    def norm_line(d):
        meta = [f"{d['type']} ({d['authority']})"]
        if d["building"]:
            meta.append("whole building")
        elif d["covers"]:
            cov = d["covers"]
            meta.append("covers " + (", ".join(cov) if len(cov) <= 12 else ", ".join(cov[:12]) + f", ... ({len(cov)})"))
        meta.append("roles " + ", ".join(d["roles"]) if d["roles"] else "all roles")
        meta += [f"during {w}" for w in d["during"]] + [f"except during {w}" for w in d["except_"]]
        meta += [f"when {a} = {b}" for a, b in d["when"]]
        if d["overrides"]:
            meta.append("exception to " + ", ".join(d["overrides"]))
        if d["action"]:
            meta.append("action " + ", ".join(d["action"]))
        return f"- {d['id']} [{'; '.join(meta)}]: {d['text']}"

    def elaborate(self, instruction, role, spaces, observed_states):
        """Return (knowledge text, trace dict)."""
        places = self.tag_places(instruction, spaces)
        sups = self.super_roles(role)
        goal_ids = self.norms_covering(places)
        route_ids = [n for n in self.route_norms() if n not in goal_ids]
        goal_norms = [self.norm(n) for n in goal_ids]
        route_norms = [self.norm(n) for n in route_ids]
        goal_norms = [d for d in goal_norms if d and (d["type"] != "Obligation" or "Evacuate" in d["action"])]
        route_norms = [d for d in route_norms if d and (d["type"] != "Obligation" or "Evacuate" in d["action"])]
        states = {a for d in goal_norms + route_norms for a, _ in d["when"]}
        L = ["Places mentioned in the instruction (matched in the ontology):"]
        L += [f"- {self.place_facts(p)}" for p in places] or ["- none found"]
        L.append(f"Role hierarchy: {role} is a kind of {', '.join(sups)} and inherits its norms."
                 if sups else f"Role hierarchy: {role} has no parent role.")
        L.append("Norms about the places mentioned:")
        L += [self.norm_line(d) for d in goal_norms] or ["- none"]
        L.append("Norms about corridors, gates and passages, and building-wide norms:")
        L += [self.norm_line(d) for d in route_norms] or ["- none"]
        L.append("State variables used by these norms (observed now):")
        L += [f"- {s}" for s in self.state_facts(states, observed_states)] or ["- none"]
        L.append("Priority: safety norms beat regulation norms; an exception beats the norm it is an exception to.")
        trace = dict(tagged_places=places, super_roles=sups, goal_norms=[d["id"] for d in goal_norms],
                     route_norms=[d["id"] for d in route_norms])
        return "\n".join(L), trace
