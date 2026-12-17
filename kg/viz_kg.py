"""Draw the DeoNav ontology and the knowledge graph of each environment (Graphviz).

    python3 viz_kg.py            # schema + S, M, C (+ C hub close-up)

Reads deonav.ttl and out/env_X.ttl, writes out/fig/*.png and *.svg.
"""
import re
import subprocess
import textwrap
from pathlib import Path

from rdflib import Graph, Namespace
from rdflib.namespace import RDF, RDFS

HERE = Path(__file__).resolve().parent
FIG = HERE / "out" / "fig"
FIG.mkdir(parents=True, exist_ok=True)
DN = Namespace("https://w3id.org/deonav/ont#")

MOD_STYLE = {DN.Prohibition: ("#fde2e2", "#c53030", "Prohibition"),
             DN.Permission: ("#def7e5", "#2f855a", "Permission"),
             DN.Obligation: ("#e1ecfb", "#2b6cb0", "Obligation")}
ACCESS_FILL = {DN.Restricted: "#f8dcc0", DN.Public: "#e4dcf6", DN.Normal: "#dbe7f5"}
FONT = "Helvetica"


def short(u):
    s = str(u)
    return s.split("#")[-1] if "#" in s else s.rsplit("/", 1)[-1]


def nid(u):
    return '"' + short(u) + '"'


def wrap(t, w=30):
    return "\\n".join(textwrap.wrap(t, w))


def render(dot, name, engine="dot"):
    p = FIG / f"{name}.dot"
    p.write_text(dot)
    for fmt in ("png", "svg"):
        subprocess.run([engine] + (["-n2"] if engine == "neato" else []) +
                       [f"-T{fmt}", "-Gdpi=170" if fmt == "png" else "-Gdpi=72",
                        str(p), "-o", str(FIG / f"{name}.{fmt}")], check=True)
    return FIG / f"{name}.png"


# ---------------------------------------------------------------- schema
def schema():
    C = lambda n, fill, extra="": f'  "{n}" [label="{n}", fillcolor="{fill}"{extra}];'
    topo, agents, state, norm = "#dbe7f5", "#f3e8c8", "#e9e4f5", "#f6dede"
    L = ["digraph schema {", f'  graph [rankdir=LR, fontname="{FONT}", fontsize=22, nodesep=0.35, ranksep=0.7,'
         ' labelloc=t, label="DeoNav ontology (TBox): four modules", pad=0.3];',
         f'  node [shape=box, style="rounded,filled", fontname="{FONT}", fontsize=13, color="#4a5568"];',
         f'  edge [fontname="{FONT}", fontsize=10, color="#4a5568"];']

    def cluster(name, title, color, nodes):
        L.append(f'  subgraph cluster_{name} {{ label="{title}"; style="rounded,dashed"; color="{color}"; '
                 f'fontsize=16; fontcolor="{color}";')
        L.extend("  " + n for n in nodes)
        L.append("  }")

    cluster("topo", "(1) Building topology", "#2b6cb0", [
        C("bot:Building", topo), C("Building", topo), C("Zone", topo), C("Space", topo),
        C("Room", topo), C("CirculationSpace", topo), C("Corridor", topo), C("Lobby", topo),
        C("HubCorridor", topo), C("FactoryAisle", topo), C("RoomType", topo), C("AccessLevel", topo),
        C("Connection", topo), C("Door", topo), C("Opening", topo), C("Gate", topo), C("FireDoor", topo),
        C("Object", topo), '"acc" [shape=note, fillcolor="#ffffff", label="Public, Normal, Restricted"];'])
    cluster("agent", "(2) Agents", "#975a16", [C("Role", agents)])
    cluster("state", "(3) States and time", "#6b46c1", [
        C("StateVariable", state), C("StateSource", state), C("StateCondition", state),
        C("TimeWindow", state), C("time:Interval", state),
        '"src" [shape=note, fillcolor="#ffffff", label="LiDAR, Schedule, BuildingSystem"];'])
    cluster("norm", "(4) Deontic norms", "#c53030", [
        C("Norm", norm), C("Prohibition", "#fde2e2"), C("Permission", "#def7e5"), C("Obligation", "#e1ecfb"),
        C("Authority", norm), C("Action", norm),
        '"lvl" [shape=note, fillcolor="#ffffff", label="Safety = 3\\nRegulation = 2\\nRequest = 1"];',
        '"act" [shape=note, fillcolor="#ffffff", label="SpeedLimit, QuietMode, Announce,\\nYieldToAGV, Evacuate, KeepRight"];',
        ])
    sub = [("Building", "bot:Building"), ("Room", "Space"), ("CirculationSpace", "Space"),
           ("Corridor", "CirculationSpace"), ("Lobby", "CirculationSpace"), ("HubCorridor", "Corridor"),
           ("FactoryAisle", "Corridor"), ("Door", "Connection"), ("Opening", "Connection"),
           ("Gate", "Connection"), ("FireDoor", "Gate"), ("Prohibition", "Norm"), ("Permission", "Norm"),
           ("Obligation", "Norm"), ("TimeWindow", "time:Interval")]
    for a, b in sub:
        L.append(f'  "{a}" -> "{b}" [arrowhead=empty, style=solid, color="#718096"];')
    props = [("Connection", "Space", "connects (2)"), ("Space", "Space", "adjacentTo"),
             ("Space", "Zone", "inZone"), ("Space", "Building", "inBuilding"),
             ("Building", "Space", "entrance / exit"), ("Space", "RoomType", "hasRoomType"),
             ("Space", "AccessLevel", "accessLevel"), ("Object", "Space", "locatedIn"),
             ("Role", "Role", "subRoleOf"), ("StateVariable", "Space", "about"),
             ("StateVariable", "StateSource", "source"), ("StateCondition", "StateVariable", "variable"),
             ("Norm", "Space", "onSpace / covers"), ("Norm", "Connection", "onConnection"),
             ("Norm", "Zone", "onZone"), ("Norm", "RoomType", "onRoomType"),
             ("Norm", "AccessLevel", "onAccessLevel"), ("Norm", "Role", "appliesToRole"),
             ("Norm", "TimeWindow", "during / exceptDuring"), ("Norm", "StateCondition", "whenState"),
             ("Norm", "Authority", "authority"), ("Norm", "Norm", "overrides"),
             ("Obligation", "Action", "action + parameter")]
    for a, b, lab in props:
        col = "#c53030" if a in ("Norm", "Obligation") else "#2d3748"
        L.append(f'  "{a}" -> "{b}" [label=" {lab} ", color="{col}", fontcolor="{col}"];')
    for a, b in (("Authority", "lvl"), ("Action", "act"), ("AccessLevel", "acc"), ("StateSource", "src")):
        L.append(f'  "{a}" -> "{b}" [style=dotted, arrowhead=none];')
    L.append("}")
    return render("\n".join(L), "ontology_schema")


# ---------------------------------------------------------------- environment graph
def _g(key):
    g = Graph().parse(HERE.parent / "DeoNav-Data" / "knowledge" / "graphs" / f"env_{key}.ttl")
    title = str(next(g.objects(None, RDFS.label)))
    for o in g.subjects(RDF.type, None):
        pass
    onto_label = [str(o) for s_, o in g.subject_objects(RDFS.label) if str(s_).endswith(f"/env/{key}")]
    return g, (onto_label[0] if onto_label else title)


def building_panel(key, focus=None, name=None, title=None):
    """Topology graph drawn on the floor-plan coordinates (neato -n2)."""
    g, etitle = _g(key)
    keep = (lambda s: True) if focus is None else (lambda s: re.match(focus, short(s)) is not None)
    spaces = [s for s in g.subjects(DN.accessLevel, None) if keep(s)]
    sset = set(spaces)
    big = focus is None and key == "C"
    names = {s: re.sub(r"\s*\(.*?\)", "", str(g.value(s, RDFS.label))) for s in spaces}
    xs = [float(g.value(s, DN.x)) for s in spaces]; ys = [float(g.value(s, DN.y)) for s in spaces]
    span = max(max(xs) - min(xs), 1)
    k = (1900 if big else 1150) / span
    norms_on = {}
    for n in g.subjects(DN.normId, None):
        if (n, DN.onBuilding, None) in g:
            continue
        for t in g.objects(n, DN.covers):
            norms_on.setdefault(t, []).append(short(n).split("-N")[1])
    L = [f"digraph b{key} {{", f'  graph [splines=true, outputorder=edgesfirst, pad=0.4, fontname="{FONT}", '
         f'fontsize=22, labelloc=t, label="{title or etitle}\\nBuilding layer: spaces (nodes) connected by doors '
         f'and openings; red = gate; small red numbers = rules attached"];',
         f'  node [fontname="{FONT}", fontsize={11 if big else 13}, style="rounded,filled", shape=box, '
         f'color="#4a5568", margin="0.05,0.03"];', '  edge [dir=none, color="#718096", penwidth=1.2];']

    def P(x, y):
        return f'"{(x - min(xs)) * k:.1f},{(y - min(ys)) * k:.1f}!"'
    for s in spaces:
        x, y = float(g.value(s, DN.x)), float(g.value(s, DN.y))
        acc = g.value(s, DN.accessLevel)
        circ = (s, RDF.type, DN.Room) not in g
        tags = norms_on.get(s, [])
        xl = f', xlabel=<<font color="#c53030" point-size="{9 if big else 11}">{" ".join(sorted(tags))}</font>>' if tags else ""
        if circ:
            L.append(f'  {nid(s)} [pos={P(x, y)}, shape=ellipse, style=filled, fillcolor="#edf2f7", '
                     f'label="{short(s)}", fontsize={10 if big else 12}{xl}];')
        else:
            rl = short(s) if big else short(s) + "\\n" + wrap(names[s].replace('"', "'"), 14)
            L.append(f'  {nid(s)} [pos={P(x, y)}, fillcolor="{ACCESS_FILL[acc]}", label="{rl}"{xl}];')
    for c in set(g.subjects(DN.connects, None)):
        a, b = list(g.objects(c, DN.connects))
        if not (a in sset and b in sset):
            continue
        if (c, RDF.type, DN.Gate) in g or (c, RDF.type, DN.FireDoor) in g:
            x, y = float(g.value(c, DN.x)), float(g.value(c, DN.y))
            tags = " ".join(sorted(norms_on.get(c, [])))
            L.append(f'  {nid(c)} [pos={P(x, y)}, shape=diamond, style=filled, fillcolor="#c53030", '
                     f'fontcolor="#c53030", label="", width=0.22, height=0.22, '
                     f'xlabel=<<b>{short(c)}</b><br/><font point-size="10">rules {tags}</font>>, fontsize=12];')
            for e in (a, b):
                L.append(f'  {nid(e)} -> {nid(c)} [color="#c53030", penwidth=2.4, style=dashed];')
        else:
            L.append(f'  {nid(a)} -> {nid(b)};')
    L.append("}")
    return render("\n".join(L), (name or f"env_{key}") + "_building", engine="neato")


def rules_panel(key, focus=None, name=None, title=None):
    """Flowchart: conditions (who / when / state) -> norm -> target (where) -> action."""
    g, etitle = _g(key)
    keep = (lambda s: True) if focus is None else (lambda s: re.match(focus, short(s)) is not None)
    lab = {s: str(o) for s, o in g.subject_objects(RDFS.label)}
    def keep_el(t):
        ends = list(g.objects(t, DN.connects))
        return keep(t) or (len(ends) == 2 and all(keep(e) for e in ends))
    norms = [n for n in g.subjects(DN.normId, None)
             if focus is None or (any(keep_el(t) for t in g.objects(n, DN.covers)) and (n, DN.onBuilding, None) not in g)]
    norms.sort(key=lambda n: str(g.value(n, DN.normId)))
    L = [f"digraph r{key} {{", f'  graph [rankdir=LR, fontname="{FONT}", fontsize=22, labelloc=t, pad=0.4, '
         f'nodesep=0.18, ranksep=0.9, label="{title or etitle}\\nRule layer: condition  →  norm  →  target  →  action"];',
         f'  node [fontname="{FONT}", fontsize=11, style=filled, color="#4a5568"];',
         f'  edge [fontname="{FONT}", fontsize=9];']
    cols = {"cond": [], "tgt": [], "act": []}
    seen = {}

    def node(kind, key2, label, shape, fill, col="#4a5568"):
        if key2 not in seen:
            seen[key2] = f'"n{len(seen)}"'
            cols[kind].append(f'    {seen[key2]} [shape={shape}, fillcolor="{fill}", color="{col}", label="{label}"];')
        return seen[key2]
    E = []
    for n in norms:
        cls = next(c for c in MOD_STYLE if (n, RDF.type, c) in g)
        fill, col, mname = MOD_STYLE[cls]
        auth = short(g.value(n, DN.authority))
        pw = 3.2 if auth == "Safety" else 1.3
        txt = "<br/>".join(textwrap.wrap(str(g.value(n, DN.normText)).replace("&", "and"), 40))
        L.append(f'  {nid(n)} [shape=box, fillcolor="{fill}", color="{col}", penwidth={pw}, '
                 f'label=<<b>{short(n)}</b>  {mname} · {auth}<br/><font point-size="9">{txt}</font>>];')
        conds = 0
        for r in g.objects(n, DN.appliesToRole):
            E.append(f'  {node("cond", ("r", r), short(r), "ellipse", "#f3e8c8", "#975a16")} -> {nid(n)} '
                     f'[color="#975a16"];'); conds += 1
        for p, word in ((DN.during, "during"), (DN.exceptDuring, "except")):
            for w in g.objects(n, p):
                st, en = str(g.value(w, DN.start))[:5], str(g.value(w, DN.end))[:5]
                days = [short(d)[:3] for d in g.objects(w, DN.onDay)]
                dl = "Mon-Fri" if len(days) == 5 else " ".join(days)
                l2 = ("NOT " if word == "except" else "") + f"{st}-{en}" + (f" {dl}" if dl else "")
                E.append(f'  {node("cond", ("w", l2), l2, "note", "#ffffff", "#6b46c1")} -> {nid(n)} '
                         f'[color="#6b46c1"];'); conds += 1
        for cnd in g.objects(n, DN.whenState):
            v = short(g.value(cnd, DN.variable)).replace("state_", "")
            l2 = f"{v} = {g.value(cnd, DN.value)}"
            E.append(f'  {node("cond", ("s", l2), l2, "hexagon", "#e9e4f5", "#6b46c1")} -> {nid(n)} '
                     f'[color="#6b46c1"];'); conds += 1
        if not conds:
            E.append(f'  {node("cond", ("all",), "always · everyone", "ellipse", "#ffffff", "#a0aec0")} -> '
                     f'{nid(n)} [color="#a0aec0"];')
        for m in g.objects(n, DN.overrides):
            E.append(f'  {nid(n)} -> {nid(m)} [color="#2f855a", penwidth=2.4, constraint=false, '
                     f'label=" overrides ", fontcolor="#2f855a", style=bold];')
        sel = [(DN.onSpace, ""), (DN.onConnection, "Gate "), (DN.onZone, "Zone "), (DN.onRoomType, "Type "),
               (DN.onAccessLevel, "Access "), (DN.onBuilding, "Whole building ")]
        tg = []
        for p, pre in sel:
            vals = [t for t in g.objects(n, p)]
            if not vals:
                continue
            if p == DN.onSpace:
                names = ", ".join(f"{short(t)}" for t in sorted(vals, key=short))
                tg.append("Space " + names)
            elif p == DN.onBuilding:
                tg.append("Whole building")
            else:
                tg.append(pre + " / ".join(short(t) for t in vals))
        tl = "\\n∧ ".join(textwrap.fill(t, 34).replace("\n", "\\n") for t in tg)
        shape, tfill, tcol = ("diamond", "#fff5f5", "#c53030") if (n, DN.onConnection, None) in g else \
            ("box", "#f7fafc", "#2b6cb0")
        E.append(f'  {nid(n)} -> {node("tgt", ("t", tl), tl, shape if shape != "diamond" else "box", tfill, tcol)} '
                 f'[color="{col}", penwidth=1.4];')
        if (n, DN.action, None) in g:
            a = short(g.value(n, DN.action)); par = g.value(n, DN.parameter)
            l2 = a + (f" ≤ {par} m/s" if par is not None else "")
            E.append(f'  {node("tgt", ("t", tl), tl, "box", tfill, tcol)} -> '
                     f'{node("act", ("a", l2), l2, "cds", "#e1ecfb", "#2b6cb0")} [color="#2b6cb0", style=dashed];')
    for kind, title2, color in (("cond", "WHO / WHEN / STATE", "#6b46c1"), ("tgt", "WHERE (target)", "#2b6cb0"),
                                ("act", "WHAT the robot must do", "#2b6cb0")):
        if cols[kind]:
            L.append(f'  subgraph cluster_{kind} {{ label="{title2}"; style="rounded,dashed"; color="{color}"; '
                     f'fontcolor="{color}"; fontsize=15;')
            L += cols[kind]
            L.append("  }")
    L += E
    L.append('  lg [shape=plaintext, style="", label=<<table border="0" cellspacing="3"><tr>'
             '<td bgcolor="#fde2e2">Prohibition</td><td bgcolor="#def7e5">Permission</td>'
             '<td bgcolor="#e1ecfb">Obligation</td><td>thick border = Safety, thin = Regulation</td>'
             '<td><font color="#2f855a"><b>green = overrides (exception)</b></font></td>'
             '<td>ellipse = role · note = time window · hexagon = observed state</td></tr></table>>];')
    L.append("}")
    return render("\n".join(L), (name or f"env_{key}") + "_rules")


def combined(key, focus=None, name=None, title=None):
    from PIL import Image
    a = Image.open(building_panel(key, focus, name, title)).convert("RGB")
    b = Image.open(rules_panel(key, focus, name, title)).convert("RGB")
    W = max(a.width, b.width)
    out = Image.new("RGB", (W, a.height + b.height + 60), "white")
    out.paste(a, ((W - a.width) // 2, 0))
    out.paste(b, ((W - b.width) // 2, a.height + 60))
    p = FIG / f"{name or f'env_{key}'}_graph.png"
    out.save(p)
    return p


if __name__ == "__main__":
    print(schema())
    for k in "SMC":
        print(combined(k))
    print(combined("C", focus=r"^(H-\d\d|CHN|CH|F-\d\d|FA|CF2|CFB)$", name="env_C_hub",
                   title="C - central hub: food court and smart factory"))
