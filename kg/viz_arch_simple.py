"""Simplified DeoNav architecture (main components only).

    python3 viz_arch_simple.py  ->  out/fig/architecture_simple.png / .pdf / .svg
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Ellipse, FancyArrowPatch, FancyBboxPatch

FIG = Path(__file__).resolve().parent / "out" / "fig"
GREEN, BLUE, ORANGE, RED, PURPLE, GREY = "#2f855a", "#2b6cb0", "#975a16", "#c53030", "#6b46c1", "#4a5568"
FILL = {GREEN: "#dff3e7", BLUE: "#dbe7f5", ORANGE: "#f8ecd0", RED: "#fde2e2", PURPLE: "#e9e4f5", GREY: "#edf2f7"}

fig = plt.figure(figsize=(16, 7.6))
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, 160)
ax.set_ylim(0, 76)
ax.axis("off")
B = {}


def box(name, x, y, w, h, title, sub, col, lw=2.0, cyl=False, tag=None):
    if cyl:
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=0.3", fc=FILL[col], ec=col,
                                    lw=lw, zorder=2))
        ax.add_patch(Ellipse((x + w / 2, y + h), w, 3.0, fc=FILL[col], ec=col, lw=lw, zorder=3))
        ax.add_patch(Ellipse((x + w / 2, y), w, 3.0, fc=FILL[col], ec=col, lw=lw, zorder=1))
    else:
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0,rounding_size=1.4", fc=FILL[col], ec=col,
                                    lw=lw, zorder=2))
    nt = title.count("\n")
    ax.text(x + w / 2, y + h / 2 + 2.2 + 1.2 * nt, title, ha="center", va="center", fontsize=14, fontweight="bold",
            color="#1a202c", zorder=4)
    ax.text(x + w / 2, y + h / 2 - 2.4, sub, ha="center", va="center", fontsize=10.5, color="#2d3748",
            zorder=4, linespacing=1.2)
    if tag:
        ax.text(x + 1.0, y + h - 1.0, tag, fontsize=9, fontweight="bold", color="white", va="top", zorder=6,
                bbox=dict(boxstyle="round,pad=0.25", fc=col, ec="none"))
    B[name] = (x, y, w, h)


def P(name, s):
    x, y, w, h = B[name]
    k, f = s[0], (int(s[1:]) / 100 if len(s) > 1 else 0.5)
    return {"l": (x, y + h * f), "r": (x + w, y + h * f), "t": (x + w * f, y + h), "b": (x + w * f, y)}[k]


def arrow(a, sa, b, sb, col, label="", rad=0.0, ls="-", lw=2.4, lpos=0.5, loff=(0, 1.6), lsize=10.5):
    p, q = P(a, sa), P(b, sb)
    ax.add_patch(FancyArrowPatch(p, q, arrowstyle="-|>", mutation_scale=18, color=col, lw=lw, ls=ls,
                                 connectionstyle=f"arc3,rad={rad}", zorder=3, shrinkA=1, shrinkB=1))
    if label:
        ax.text(p[0] + (q[0] - p[0]) * lpos + loff[0], p[1] + (q[1] - p[1]) * lpos + loff[1], label,
                fontsize=lsize, color=col, ha="center", va="center", zorder=6, style="italic",
                bbox=dict(fc="white", ec="none", pad=0.5, alpha=0.95))


ax.text(80, 72.5, "DeoNav architecture", ha="center", fontsize=20, fontweight="bold", color="#102a43", va="center")
ax.text(80, 68.6, "the LLM understands · the arbiter decides · the planner only uses permitted places",
        ha="center", fontsize=12.5, color="#4a5568", style="italic", va="center")

box("human", 2, 41, 28, 15, "Human instruction", "“Go to the assembly line,\navoid aisle FA”", GREEN, tag="START")
box("role", 2, 15, 28, 13, "Authenticated role", "badge / account\n(none → Visitor)", GREEN, tag="START")
box("llm", 40, 41, 25, 15, "LLM / SLM", "understands the sentence\n(fixed prompt)", ORANGE)
box("ctx", 75, 52, 30, 11, "Context", "LiDAR states · time", GREEN, lw=1.6)
box("arb", 75, 25, 30, 20, "Deontic arbiter", "clingo · priorities + exceptions\ndecides what is permitted", RED,
    lw=3.0)
box("kg", 75, 4, 30, 11, "Knowledge graph", "ontology + rules + environment", BLUE, cyl=True)
box("plan", 114, 32, 22, 13, "Planner", "norm-aware\npermitted graph only", PURPLE)
box("robot", 142, 32, 16, 13, "Robot", "PyRoboSim\nGazebo + Nav2", GREY)
box("refuse", 114, 9, 22, 12, "Refuse / no route", "with explanation\n(rule IDs)", RED, lw=1.6)

arrow("human", "r", "llm", "l", GREEN, "sentence")
arrow("llm", "r30", "arb", "l80", ORANGE, "typed request\n{goal, avoid}", lpos=0.5, loff=(0, 4.2))
arrow("role", "r", "arb", "l25", GREEN, "role (not sent to the LLM)", lpos=0.45, loff=(0, 2.0))
arrow("ctx", "b", "arb", "t", GREEN)
arrow("kg", "t", "arb", "b", BLUE, "norms", loff=(4, 0))
arrow("arb", "r70", "plan", "l", RED, "permitted\nplaces", lpos=0.5, loff=(0, 3.4))
arrow("arb", "r20", "refuse", "l", RED, "forbidden", lpos=0.5, loff=(0, -2.6))
arrow("plan", "r", "robot", "l", PURPLE, "certified\nwaypoints", lpos=0.5, loff=(0, -4.6), lsize=9.5)
arrow("robot", "t", "ctx", "r", GREEN, "LiDAR feedback", rad=0.35, ls="--", lw=1.8, lpos=0.5, loff=(4, 4))

for fmt, dpi in (("png", 220), ("pdf", None), ("svg", None)):
    fig.savefig(FIG / f"architecture_simple.{fmt}", dpi=dpi, facecolor="white")
print(FIG / "architecture_simple.png")
