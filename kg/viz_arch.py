"""Methodology architecture of DeoNav (hand-placed layout, matplotlib).

    python3 viz_arch.py   ->  out/fig/architecture.png / .pdf / .svg
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, FancyArrowPatch, FancyBboxPatch, Polygon

FIG = Path(__file__).resolve().parent / "out" / "fig"
FIG.mkdir(parents=True, exist_ok=True)

GREEN, BLUE, ORANGE, RED, PURPLE, GREY = "#2f855a", "#2b6cb0", "#975a16", "#c53030", "#6b46c1", "#4a5568"
LIGHT = {GREEN: "#eef8f2", BLUE: "#eef4fc", ORANGE: "#fdf6e9", RED: "#fdf1f1", PURPLE: "#f5f2fc", GREY: "#f5f7fa"}
FILL = {GREEN: "#dff3e7", BLUE: "#dbe7f5", ORANGE: "#f8ecd0", RED: "#fde2e2", PURPLE: "#e9e4f5", GREY: "#edf2f7"}

fig = plt.figure(figsize=(18, 11.6))
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, 180)
ax.set_ylim(0, 116)
ax.axis("off")
B = {}


def panel(x, y, w, h, title, col, dashed=False, right=False):
    ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1.6", fc=LIGHT[col],
                                ec=col, lw=1.6, ls="--" if dashed else "-", zorder=0))
    ax.text(x + w - 1.6 if right else x + 1.6, y + h - 1.6, title, color=col, fontsize=13.5, fontweight="bold",
            va="top", ha="right" if right else "left", zorder=5)


def box(name, x, y, w, h, title, sub="", col=GREY, fill="#ffffff", lw=1.3, shape="round", tsize=10.8):
    if shape == "diamond":
        ax.add_patch(Polygon([(x, y + h / 2), (x + w / 2, y + h), (x + w, y + h / 2), (x + w / 2, y)],
                             closed=True, fc=fill, ec=col, lw=lw, zorder=2))
    elif shape == "note":
        f = 1.6
        ax.add_patch(Polygon([(x, y), (x + w, y), (x + w, y + h - f), (x + w - f, y + h), (x, y + h)],
                             closed=True, fc=fill, ec=col, lw=lw, zorder=2))
        ax.plot([x + w - f, x + w - f, x + w], [y + h, y + h - f, y + h - f], color=col, lw=lw * 0.8, zorder=3)
    elif shape == "cyl":
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.4", fc=fill, ec=col,
                                    lw=lw, zorder=2))
        ax.add_patch(Ellipse((x + w / 2, y + h), w, 2.0, fc=fill, ec=col, lw=lw, zorder=3))
        ax.add_patch(Ellipse((x + w / 2, y), w, 2.0, fc=fill, ec=col, lw=lw, zorder=1))
    else:
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1.0", fc=fill, ec=col,
                                    lw=lw, zorder=2))
    cy = y + h / 2
    if sub:
        nsub = sub.count("\n") + 1
        dy = 1.3 + 0.75 * (nsub - 1)
        ax.text(x + w / 2, cy + dy, title, ha="center", va="center", fontsize=tsize, fontweight="bold",
                color="#1a202c", zorder=4)
        ax.text(x + w / 2, cy - 1.25, sub, ha="center", va="center", fontsize=8.6, color="#2d3748",
                zorder=4, linespacing=1.15)
    else:
        ax.text(x + w / 2, cy, title, ha="center", va="center", fontsize=tsize, fontweight="bold",
                color="#1a202c", zorder=4)
    B[name] = (x, y, w, h)


def side(name, s):
    x, y, w, h = B[name]
    import re as _re
    m = _re.match(r"^([lrtb])(\d+)$", s)
    if m:
        f = int(m.group(2)) / 100
        return {"l": (x, y + h * f), "r": (x + w, y + h * f), "t": (x + w * f, y + h), "b": (x + w * f, y)}[m.group(1)]
    return {"t": (x + w / 2, y + h), "b": (x + w / 2, y), "l": (x, y + h / 2), "r": (x + w, y + h / 2),
            "tl": (x + w * 0.25, y + h), "tr": (x + w * 0.75, y + h), "bl": (x + w * 0.25, y),
            "br": (x + w * 0.75, y)}[s]


def arrow(a, sa, b, sb, col=GREY, lw=1.6, label="", rad=0.0, ls="-", lpos=0.5, loff=(0, 1.0), lcol=None,
          lsize=9):
    p, q = side(a, sa), side(b, sb)
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=14, color=col, lw=lw, ls=ls,
                                 connectionstyle=f"arc3,rad={rad}", zorder=3, shrinkA=1, shrinkB=1))
    if label:
        mx, my = p[0] + (q[0] - p[0]) * lpos + loff[0], p[1] + (q[1] - p[1]) * lpos + loff[1]
        ax.text(mx, my, label, fontsize=lsize, color=lcol or col, ha="center", va="center", zorder=6,
                bbox=dict(fc="white", ec="none", pad=0.6, alpha=0.9))


# ------------------------------------------------------------------ title
ax.text(90, 113.2, "DeoNav: norm-aware LLM navigation for a camera-free robot (2D LiDAR + odometry)",
        ha="center", va="center", fontsize=19, fontweight="bold", color="#102a43")
ax.text(90, 109.6, "The LLM only understands the request; the deontic arbiter decides what is permitted",
        ha="center", va="center", fontsize=13, color="#4a5568", style="italic")

# ------------------------------------------------------------------ 1 inputs
panel(1.5, 52, 60, 54, "1 · Inputs at run time", GREEN)
box("human", 4, 88, 26, 12, "Human instruction", "voice or text, any language\n“Go to the assembly line,\navoid aisle FA”",
    GREEN, FILL[GREEN], lw=2.4)
box("badge", 4, 74.5, 26, 8.5, "Identification", "badge NFC · university account\nvisitor QR code", GREEN)
box("role", 4, 55, 26, 13, "Authenticated role", "Visitor · Student · Staff\nTrainedOperator · Maintenance\nAdmin   (none → Visitor)",
    GREEN, FILL[GREEN], lw=2.4)
for yy in (99.2, 67.2):
    ax.text(5.0, yy, "START", fontsize=8.5, fontweight="bold", color="white", zorder=6, va="center",
            bbox=dict(boxstyle="round,pad=0.25", fc=GREEN, ec="none"))
box("lidar", 34, 82, 24, 8, "2D LiDAR + odometry", "gate gap open / closed\ncrowd level", GREEN)
box("bms", 34, 73, 24, 7.5, "Building systems", "fire alarm · machines\nroom bookings", GREEN)
box("clock", 34, 65.5, 24, 6, "Clock", "day and time", GREEN)
box("states", 34, 54.5, 24, 8.5, "Context", "time · gate_FA = closed\nrobot_cell = active …", GREEN, FILL[GREEN], lw=1.8)
arrow("badge", "b", "role", "t", GREEN)
# bus collecting the context sources -> top of the Context box
bx, by = 60.2, 64.2
for nm in ("lidar", "bms", "clock"):
    x0, y0 = side(nm, "r")
    ax.plot([x0, bx], [y0, y0], color=GREEN, lw=1.5, zorder=3)
ax.plot([bx, bx], [side("lidar", "r")[1], by], color=GREEN, lw=1.5, zorder=3)
tx = side("states", "t85")[0]
ax.plot([bx, tx], [by, by], color=GREEN, lw=1.5, zorder=3)
ax.add_patch(FancyArrowPatch((tx, by), side("states", "t85"), arrowstyle="-|>", mutation_scale=12, color=GREEN,
                             lw=1.5, zorder=3, shrinkA=0, shrinkB=0.5))

# ------------------------------------------------------------------ 3 language understanding
panel(65, 70, 50, 36, "3 · Language understanding (LLM / SLM via OpenRouter)", ORANGE)
box("llm", 67.5, 90.5, 22, 9.5, "LLM / SLM parser", "5 SLM + 5 LLM\ntemperature 0 · JSON", ORANGE, FILL[ORANGE], lw=2.4)
box("prompt", 93, 90.5, 20, 9.5, "Fixed system prompt", "translate only,\nnever decide", ORANGE, shape="note")
box("req", 67.5, 81, 22, 8, "Typed request", "goal: F-02 · avoid: [FA]\nclaimed_role · status", ORANGE, shape="note")
box("ground", 67.5, 71.3, 22, 8.4, "Grounding check", "", ORANGE, "#fff7e6", shape="diamond", tsize=10)
box("clarify", 93, 72, 20, 7.5, "Ask for clarification", "unknown / ambiguous place", ORANGE, "#fff7e6")
arrow("prompt", "l", "llm", "r", ORANGE)
arrow("llm", "b", "req", "t", ORANGE)
arrow("req", "b", "ground", "t", ORANGE)
arrow("ground", "r", "clarify", "l", RED, label="no", loff=(0, 1.1))

# ------------------------------------------------------------------ 2 knowledge
panel(118.5, 60, 60, 46, "2 · Environment knowledge (built offline, once per building)", BLUE)
box("tbox", 120.5, 90, 18, 10, "DeoNav ontology", "TBox · OWL 2\nBOT + OWL-Time", BLUE)
box("rules", 140, 90, 18, 10, "Building rules", "who · where · when\nstate · exceptions", BLUE)
box("env", 159.5, 90, 17.5, 10, "Environment data", "floor plan → topology\nS · M · C", BLUE)
box("builder", 136, 81, 26, 6, "KG builder + reference check", "", BLUE, FILL[BLUE], tsize=9.8)
box("kg", 136, 71.5, 26, 6.6, "Semantic knowledge graph", "env_X.ttl · SPARQL", BLUE, FILL[BLUE], lw=2.4, shape="cyl")
box("catalog", 120.5, 61.5, 17, 7, "Place catalogue", "IDs + names", BLUE, shape="note")
box("shacl", 140, 61.5, 17, 7, "SHACL validation", "structure · values", BLUE)
box("facts", 159.5, 61.5, 17.5, 7, "Logic facts", "norms + topology", BLUE, shape="note")
arrow("tbox", "b", "builder", "l", BLUE, rad=0.25)
arrow("rules", "b", "builder", "t", BLUE)
arrow("env", "b", "builder", "r", BLUE, rad=-0.25)
arrow("builder", "b", "kg", "t", BLUE)
arrow("kg", "l", "catalog", "t", BLUE, rad=0.3, label="export", loff=(-2.5, 1.2))
arrow("kg", "b", "shacl", "t", BLUE, label="validate", loff=(3.5, 0))
arrow("kg", "r", "facts", "t", BLUE, rad=-0.3, label="export", loff=(2.5, 1.2))

# ------------------------------------------------------------------ 4 arbitration
panel(65, 24, 50, 43, "4 · Deontic arbitration (clingo, ASP)", RED, right=True)
box("appl", 70, 53.5, 40, 9, "Applicable norms", "role (with sub-roles) · time window · observed state\nrequester’s “avoid” as lowest-priority norm", RED)
box("confl", 70, 43, 40, 9, "Conflict resolution", "Safety (3) > Regulation (2) > Request (1)\ndeclared exception wins · unresolved → prohibition kept",
    RED, FILL[RED], lw=2.4)
box("deont", 70, 34, 40, 7.5, "Status of every place and gate", "forbidden · permitted · obliged", RED)
box("goalq", 77, 25.2, 26, 7.4, "Goal forbidden?", "", RED, "#fff5f5", shape="diamond", tsize=10.2)
arrow("appl", "b", "confl", "t", RED)
arrow("confl", "b", "deont", "t", RED)
arrow("deont", "b", "goalq", "t", RED)
box("refuse", 38, 24.9, 23, 8.5, "Refuse + explain", "“C-N08: only trained\noperators may enter”", RED, FILL[RED])
arrow("goalq", "l", "refuse", "r", RED, label="yes", loff=(0, 1.2))

# ------------------------------------------------------------------ 5 planning
panel(118.5, 21, 60, 36, "5 · Norm-aware planning and certified output", PURPLE)
box("plan", 128, 44, 40, 8, "Planner on the permitted graph", "Dijkstra · rooms crossed only if transit allowed", PURPLE, FILL[PURPLE])
box("routeq", 135.5, 34.4, 25, 7.4, "Route found?", "", PURPLE, "#f7f4fd", shape="diamond", tsize=10.2)
box("plan_ok", 150, 22.8, 27, 9.5, "Certified plan", "waypoints · gates · obligations\nexplanation with rule IDs", PURPLE,
    FILL[PURPLE], lw=2.6)
box("relax", 120.5, 22.8, 27, 9.5, "Minimal relaxation", "drop the fewest “avoid” wishes\nnever a regulation or safety rule", PURPLE)
arrow("plan", "b", "routeq", "t", PURPLE)
arrow("routeq", "r", "plan_ok", "t", GREEN, label="yes", rad=-0.3, loff=(2.0, 1.4), lcol=GREEN)
arrow("routeq", "l", "relax", "t", RED, label="no", rad=0.3, loff=(-2.0, 1.4), lcol=RED)
arrow("relax", "t25", "plan", "l", PURPLE, ls="--", rad=-0.5, label="retry", loff=(-3.0, 0.5))

# ------------------------------------------------------------------ bottom row
panel(1.5, 1.5, 60, 20.5, "7 · Evaluation", GREY, dashed=True)
ax.text(4, 15.2, "• 30 instructions (10 per environment) × every role × S, M, C\n"
                 "• 5 SLM + 5 LLM through OpenRouter, same fixed prompts\n"
                 "• DeoNav vs LLM-only baseline; ablations reuse parses (0 calls)\n"
                 "• metrics: correct · unsafe · over-refusal · parse accuracy",
        fontsize=9.6, va="top", ha="left", color="#2d3748", linespacing=1.6)
box("noroute", 89, 9, 26, 9, "No permitted route + explain", "rules that block every route", RED, FILL[RED], tsize=10)
arrow("relax", "l30", "noroute", "r", RED, ls="--", rad=0.25, label="nothing left\nto relax", lpos=0.55, loff=(-3.5, 0.5),
      lsize=8.5)
# legend
lx, ly = 66, 19
ax.text(lx, ly, "Arrows", fontsize=10, fontweight="bold", color="#2d3748", va="top")
for i, (c, t) in enumerate(((GREEN, "run-time inputs / accepted"), (BLUE, "offline knowledge"), (ORANGE, "language understanding"),
                            (RED, "refusal / no route"), (PURPLE, "planning"))):
    yy = ly - 4 - i * 3.2
    ax.add_patch(FancyArrowPatch((lx, yy), (lx + 4.5, yy), arrowstyle="-|>", mutation_scale=11, color=c, lw=1.8))
    ax.text(lx + 5.5, yy, t, fontsize=8.6, va="center", color="#2d3748")

panel(121, 1.5, 57.5, 18, "6 · Execution in simulation", GREY)
box("p1", 123, 3, 18, 11.5, "Phase 1", "PyRoboSim 2D\nA*, forbidden\ngates closed", GREY)
box("p2", 143, 3, 18, 11.5, "Phase 2", "Gazebo · ROS 2 · Nav2\nKeepout + Speed\nfilters", GREY)
box("fb", 163, 2.5, 14.5, 13, "Feedback", "LiDAR sees a\nchange → new\nstate → back\nto step 4", GREEN, FILL[GREEN],
    shape="note", tsize=9.6)
arrow("p2", "r", "fb", "l", GREEN, ls="--")
arrow("plan_ok", "b", "p2", "t", PURPLE, lw=2.4, label="certified waypoints", lpos=0.45, loff=(-10, 0.6))

# ------------------------------------------------------------------ main cross-panel arrows
arrow("human", "r", "llm", "l", GREEN, lw=2.6, label="sentence", lpos=0.5, loff=(0, 1.6))
arrow("catalog", "t", "prompt", "r", BLUE, ls="--", rad=0.25, label="place IDs", lpos=0.45, loff=(-3.5, 0))
arrow("ground", "b", "appl", "t22", GREEN, lw=2.4, label="yes", lpos=0.45, loff=(-2.4, 0))
arrow("role", "b", "appl", "l25", GREEN, lw=2.6, rad=0.35, label="role (never sent to the LLM)", lpos=0.5, loff=(4, -6.8))
arrow("states", "r", "appl", "l75", GREEN, lw=2.0, label="time + states", lpos=0.5, loff=(0, 1.6))
arrow("facts", "b", "appl", "r", BLUE, lw=2.4, rad=-0.1)
arrow("goalq", "r", "plan", "l", GREEN, lw=2.4, rad=-0.25, label="no", loff=(0, -2.6), lcol=GREEN)

for fmt, dpi in (("png", 220), ("pdf", None), ("svg", None)):
    fig.savefig(FIG / f"architecture.{fmt}", dpi=dpi, facecolor="white")
print(FIG / "architecture.png")
