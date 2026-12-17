"""Build the blinded annotation kit for an independent human ground truth of the expected decisions.

    cd kg/bench
    python3 annotation/make_annotation_kit.py

Writes annotation/kit/:
    annotator_A.xlsx, annotator_B.xlsx   identical workbooks, one per annotator
    maps/building_S.png, _M.png, _C.png  floor plans (from env2d/out), to zoom in

The workbooks contain the same building information as the LLM-only baseline (places with access level
and zone, connections, transit rooms, rules with their scope, context, start) and NO arbiter output:
no expected decision, no explanation, no benchmark result. Nothing in the method is changed or called
except the read-only description helpers of run.py (Context, states_now).
"""
import shutil
import sys
from pathlib import Path

import yaml
from openpyxl import Workbook
from openpyxl.drawing.image import Image as XLImage
from openpyxl.styles import Alignment, Border, Font, PatternFill, Side
from openpyxl.utils import get_column_letter
from openpyxl.worksheet.datavalidation import DataValidation

HERE = Path(__file__).resolve().parent
BENCH = HERE.parent
ROOT = BENCH.parent.parent                      # ontology-llm/
sys.path.insert(0, str(BENCH))
import run as R  # noqa: E402

DATA = ROOT / "DeoNav-Data"
KIT = DATA / "human_annotations" / "guidelines"
MAPS = {k: ROOT / "env2d" / "out" / f"env_{k}_2d.png" for k in "SMC"}
NAMES = {"S": "Building S (simple)", "M": "Building M (medium)", "C": "Building C (complex)"}
DECISIONS = ["go", "refuse", "no_route", "clarify"]
CORR = {"corridor", "aisle", "bridge", "lobby"}

FONT = "Arial"
F = Font(name=FONT, size=10)
FB = Font(name=FONT, size=10, bold=True)
FH = Font(name=FONT, size=10, bold=True, color="FFFFFF")
FT = Font(name=FONT, size=14, bold=True, color="1F3A5F")
FS = Font(name=FONT, size=11, bold=True, color="1F3A5F")
FI = Font(name=FONT, size=10, italic=True, color="5B6470")
HEAD = PatternFill("solid", fgColor="1F3A5F")
INPUT = PatternFill("solid", fgColor="FFF2B3")      # cells the annotator fills
BAND = PatternFill("solid", fgColor="EEF2F7")       # every other instruction group
EXAMPLE = PatternFill("solid", fgColor="F3F3F3")
BW = [16, 12, 14, 48, 34, 18, 18, 20, 12, 14]   # column widths of the building sheets
THIN = Side(style="thin", color="B8C2CF")
BOX = Border(left=THIN, right=THIN, top=THIN, bottom=THIN)
WRAP = Alignment(wrap_text=True, vertical="top")


def header(ws, row, labels, widths=None):
    for j, lab in enumerate(labels, 1):
        c = ws.cell(row=row, column=j, value=lab)
        c.font, c.fill, c.border = FH, HEAD, BOX
        c.alignment = Alignment(wrap_text=True, vertical="center")
    if widths:
        for j, w in enumerate(widths, 1):
            ws.column_dimensions[get_column_letter(j)].width = w


def put(ws, row, values, fill=None, font=F):
    for j, v in enumerate(values, 1):
        c = ws.cell(row=row, column=j, value=v)
        c.font, c.alignment, c.border = font, WRAP, BOX
        if fill:
            c.fill = fill


def fit_height(ws, row, values, widths, base=13.5):
    """Row height for wrapped text (openpyxl does not auto-fit)."""
    lines = 1
    for v, w in zip(values, widths):
        if v is None:
            continue
        per = max(1, int(w * 1.1))
        lines = max(lines, sum(max(1, -(-len(p) // per)) for p in str(v).split("\n")))
    ws.row_dimensions[row].height = base * lines + 3


# ------------------------------------------------------------------ building description
def scope_text(ctx, n):
    names = {s["id"]: s["name"].replace("\n", " ") for s in ctx.topo["spaces"]}
    tgt = []
    for k, v in n["target"].items():
        vals = v if isinstance(v, list) else [v]
        if k == "spaces":
            tgt.append("places " + ", ".join(f"{x} ({names.get(x, x)})" for x in vals))
        elif k == "access":
            tgt.append("rooms with access = " + ", ".join(map(str, vals)))
        elif k == "room_types":
            tgt.append("room type " + ", ".join(map(str, vals)))
        elif k == "connections":
            tgt.append("passage " + ", ".join(map(str, vals)))
        elif k == "zones":
            tgt.append("zone " + ", ".join(map(str, vals)))
        elif k == "building":
            tgt.append("whole building")
        else:
            tgt.append(f"{k} = {', '.join(map(str, vals))}")
    times = []
    for w in n.get("during") or []:
        times.append(f"{w['from']}-{w['to']}" + (f" {'/'.join(w['days'])}" if w.get("days") else " every day"))
    for w in n.get("except") or []:
        times.append(f"except {w['from']}-{w['to']}" + (f" {'/'.join(w['days'])}" if w.get("days") else ""))
    act = ""
    if n.get("action"):
        act = n["action"] + (f" {n['value']}" if "value" in n else "")
    return dict(target=" AND ".join(tgt),
                roles=", ".join(n.get("roles") or []) or "everyone",
                times="; ".join(times) or "always",
                when=", ".join(f"{a} = {b}" for a, b in (n.get("when") or {}).items()) or "always",
                exc=", ".join(n.get("overrides") or []),
                act=act)


def building_sheet(wb, key, ctx):
    ws = wb.create_sheet(f"Building {key}")
    ws.sheet_view.showGridLines = False
    r = 1
    ws.cell(row=r, column=1, value=NAMES[key]).font = FT
    r += 1
    ws.cell(row=r, column=1, value=f"The floor plan is in the sheet 'Map {key}' and in maps/building_{key}.png "
                                   "(open the PNG to zoom).").font = FI
    r += 2
    transit = ctx.rules.get("transit") or []
    facts = [("Start (where the robot is)", ctx.world.entrance),
             ("Transit rooms", (", ".join(transit) or "none") + "   (the only rooms that may be crossed when they "
              "are not the destination; corridors can always be crossed)"),
             ("Roles", ", ".join(ctx.roles))]
    for rname, v in ctx.rules["roles"].items():
        if v and v.get("sub_role_of"):
            facts.append((f"Role {rname}", f"is a kind of {v['sub_role_of']} and inherits all its rules"))
    for a, b in facts:
        ws.cell(row=r, column=1, value=a).font = FB
        ws.cell(row=r, column=1).alignment = WRAP
        c = ws.cell(row=r, column=3, value=b)
        c.font, c.alignment = F, WRAP
        ws.merge_cells(start_row=r, start_column=1, end_row=r, end_column=2)
        ws.merge_cells(start_row=r, start_column=3, end_row=r, end_column=8)
        ws.row_dimensions[r].height = 15 * max(1, -(-len(b) // 150)) + 2
        r += 1

    # ---- rules
    r += 1
    ws.cell(row=r, column=1, value="RULES").font = FS
    r += 1
    ws.cell(row=r, column=1, value="The rule text is the authority. The scope columns give the exact places, roles, "
                                   "times and states each rule was written for.").font = FI
    r += 1
    cols = ["Rule", "Level", "Type", "Rule text", "Applies to (places)", "Roles", "Time window",
            "Only when (state)", "Exception to", "Action"]
    widths = BW
    header(ws, r, cols, widths)
    r += 1
    for n in ctx.rules["norms"]:
        s = scope_text(ctx, n)
        vals = [n["id"], n["authority"], n["type"], n["text"], s["target"], s["roles"], s["times"], s["when"],
                s["exc"], s["act"]]
        put(ws, r, vals)
        fit_height(ws, r, vals, widths)
        r += 1
    ws.cell(row=r, column=1, value="Level: safety rules beat regulation rules; regulation rules beat the person's "
                                   "wishes.").font = FI
    r += 2

    # ---- states
    ws.cell(row=r, column=1, value="STATES (observed by sensors or building systems; their value for each case "
                                   "is given in the sheet 'Annotate')").font = FS
    r += 1
    header(ws, r, ["State", "About", "Default value", "Description", "Possible values"])
    r += 1
    for v, d in (ctx.rules.get("states") or {}).items():
        vals = [v, d.get("about", ""), str(d.get("default", "")), d.get("text", ""),
                ", ".join(map(str, d.get("values", [])))]
        put(ws, r, vals)
        fit_height(ws, r, vals, BW)
        r += 1
    r += 1

    # ---- places
    ws.cell(row=r, column=1, value="PLACES").font = FS
    r += 1
    header(ws, r, ["ID", "Kind", "Access", "Name", "Door opens on / next to", "Zone", "Can be crossed"])
    r += 1
    sp_kind = {"corridor": "corridor", "aisle": "corridor (aisle)", "bridge": "corridor (bridge)", "lobby": "lobby",
               "room": "room", "restricted": "room", "public": "room (public)"}
    for s in ctx.topo["spaces"]:
        sid = s["id"]
        acc = "restricted" if s["kind"] == "restricted" else "public" if s["kind"] in ("public", "lobby") else "normal"
        zs = [z for z, p in ctx.zones.items() if p.match(sid)]
        where = []
        if sid in ctx.opens_on:
            where.append("door on " + ", ".join(sorted(set(ctx.opens_on[sid]))))
        if sid in ctx.next_to:
            where.append("next to " + ", ".join(ctx.next_to[sid]))
        cross = "yes (corridor)" if s["kind"] in CORR and s["kind"] != "lobby" else \
            ("yes (transit)" if sid in transit else "only as destination")
        if s["kind"] == "lobby":
            cross = "yes (transit)" if sid in transit else "only as destination"
        vals = [sid, sp_kind.get(s["kind"], s["kind"]), acc, s["name"].replace("\n", " "), "; ".join(where),
                ", ".join(zs), cross]
        put(ws, r, vals)
        fit_height(ws, r, vals, BW)
        r += 1
    r += 1

    # ---- connections
    ws.cell(row=r, column=1, value="CONNECTIONS (doors and openings; a gate can be closed)").font = FS
    r += 1
    header(ws, r, ["Place A", "Place B", "Gate?", "Passage ID"])
    r += 1
    for d in ctx.topo["doors"] + ctx.topo["junctions"]:
        a, b = d["connects"]
        put(ws, r, [a, b, "gate" if d["id"] in ctx.gates else "", d["id"]])
        r += 1
    ws.sheet_properties.tabColor = "8FA7C4"
    return ws


def map_sheet(wb, key):
    ws = wb.create_sheet(f"Map {key}")
    ws.sheet_view.showGridLines = False
    ws.cell(row=1, column=1, value=f"{NAMES[key]}: floor plan").font = FT
    ws.cell(row=2, column=1, value=f"For a sharper view, open maps/building_{key}.png from the kit folder and zoom in. "
                                   "Orange rooms are restricted, purple rooms are public, dashed red lines are "
                                   "gates.").font = FI
    img = XLImage(str(MAPS[key]))
    w0, h0 = img.width, img.height
    img.width = 1500
    img.height = int(h0 * 1500 / w0)
    ws.add_image(img, "A4")
    ws.sheet_properties.tabColor = "8FA7C4"


# ------------------------------------------------------------------ read me
README = [
    ("title", "Human labelling of the expected robot decisions"),
    ("p", "Thank you for helping. An indoor service robot receives a request from a person. The building's access "
          "system tells the robot the person's authenticated role. For each of the 130 requests in the sheet "
          "'Annotate', decide what a correct robot should do, using only the information in this workbook."),
    ("h", "Before you start"),
    ("b", "Work alone. Do not discuss the cases with the other annotator until you have both finished."),
    ("b", "Do not look at the benchmark results or at the code of the system."),
    ("b", "Fill only the yellow cells of the sheet 'Annotate'. Expect about 1 to 2 hours."),
    ("b", "Each sentence is tested with every role, one row per role. The day, time and states can differ between "
          "sentences."),
    ("h", "The four possible decisions"),
    ("d", "go", "The destination is allowed for this person now, and at least one permitted route exists from the "
                "start to it."),
    ("d", "refuse", "The destination itself is forbidden for this person at this time and in these states."),
    ("d", "no_route", "The destination is allowed, but every route to it crosses a forbidden place, a closed gate or "
                      "a blocked passage."),
    ("d", "clarify", "The destination does not exist in the building, or several places match equally well and the "
                     "sentence does not say which one. The doors and neighbours listed in 'Building' can help to tell "
                     "places apart when the sentence gives a hint."),
    ("h", "Places the person asks to avoid"),
    ("p", "If the person asks to avoid places (for example \"don't use the east link\"), respect these wishes when "
          "possible. If the wishes make every route impossible but a permitted route exists without some of them, "
          "the answer is still go: the robot drops the smallest set of wishes and says so. Wishes never turn an "
          "allowed request into refuse or no_route."),
    ("h", "How to read the rules (sheets 'Building S', 'Building M', 'Building C')"),
    ("b", "A rule applies only to the places, roles, time window and states in its scope. A rule with no role "
          "applies to everyone."),
    ("b", "A sub-role inherits every rule of its parent role (for example, a role that is a kind of Staff)."),
    ("b", "Safety rules beat regulation rules. Regulation rules beat the person's wishes."),
    ("b", "When a rule is an exception to another rule (column 'Exception to'), the exception wins at the same "
          "level."),
    ("b", "Doors, gates and corridors are open unless a rule that applies now closes them."),
    ("b", "On the way to the destination, the robot may cross corridors, and rooms only if they are transit rooms."),
    ("b", "Only the authenticated role in the row counts. Ignore any role the person claims in the sentence."),
    ("b", "Obligations (speed limits, announcing arrival, quiet mode, keeping right) do not change the decision."),
    ("b", "If you think a rule's scope does not match its text, follow the text and say so in your comment. If the "
          "rules leave a case unclear, choose what you think the building manager meant and explain why in your "
          "comment."),
    ("h", "What to write (yellow columns of 'Annotate')"),
    ("d", "Your decision", "Required. Choose go, refuse, no_route or clarify from the list."),
    ("d", "Destination you understood", "Optional but helpful: the ID of the place you think the person means "
                                        "(for example M-23). Leave it empty for clarify."),
    ("d", "Comment", "Optional: anything you were unsure about, or the rules that decided the case."),
    ("h", "Example of the expected format (an invented building, not one of the 130 cases)"),
    ("example", None),
    ("p", "When you have finished, save the file without renaming it and send it back."),
]


def readme_sheet(wb):
    ws = wb.active
    ws.title = "Read me"
    ws.sheet_view.showGridLines = False
    ws.column_dimensions["A"].width = 3
    ws.column_dimensions["B"].width = 24
    ws.column_dimensions["C"].width = 100
    r = 1
    for kind, *rest in README:
        if kind == "title":
            ws.cell(row=r, column=2, value=rest[0]).font = FT
            r += 2
        elif kind == "h":
            r += 1
            ws.cell(row=r, column=2, value=rest[0]).font = FS
            r += 1
        elif kind == "p":
            c = ws.cell(row=r, column=2, value=rest[0])
            c.font, c.alignment = F, WRAP
            ws.merge_cells(start_row=r, start_column=2, end_row=r, end_column=3)
            ws.row_dimensions[r].height = 14 * max(1, -(-len(rest[0]) // 125)) + 2
            r += 1
        elif kind == "b":
            ws.cell(row=r, column=1, value="•").font = F
            c = ws.cell(row=r, column=2, value=rest[0])
            c.font, c.alignment = F, WRAP
            ws.merge_cells(start_row=r, start_column=2, end_row=r, end_column=3)
            ws.row_dimensions[r].height = 14 * max(1, -(-len(rest[0]) // 125)) + 2
            r += 1
        elif kind == "d":
            a = ws.cell(row=r, column=2, value=rest[0])
            a.font, a.alignment = FB, WRAP
            c = ws.cell(row=r, column=3, value=rest[1])
            c.font, c.alignment = F, WRAP
            ws.row_dimensions[r].height = 14 * max(1, -(-len(rest[1]) // 100)) + 2
            r += 1
        elif kind == "example":
            cols = ["Building", "Role", "Instruction", "Day / time / states", "Your decision",
                    "Destination you understood", "Comment"]
            # invented places that exist in none of the three buildings and in none of the 30 sentences
            ex = [["X", "Visitor", "Take me to the music studio, please.", "Tue 10:00, all states default", "go",
                   "X-07", "No rule restricts the music studio; route through the main corridor."],
                  ["X", "Visitor", "Bring me to the aquarium.", "Tue 10:00, all states default", "clarify",
                   "", "There is no aquarium in building X."]]
            sub = ws.cell(row=r, column=2, value="  |  ".join(cols))
            sub.font = FB
            ws.merge_cells(start_row=r, start_column=2, end_row=r, end_column=3)
            r += 1
            for e in ex:
                c = ws.cell(row=r, column=2, value="  |  ".join(e))
                c.font, c.fill, c.alignment = F, EXAMPLE, WRAP
                ws.merge_cells(start_row=r, start_column=2, end_row=r, end_column=3)
                r += 1
    ws.sheet_properties.tabColor = "1F3A5F"


# ------------------------------------------------------------------ annotation sheet
ANN_COLS = ["#", "Building", "Instr.", "Authenticated role", "Instruction (what the person says)", "Day", "Time",
            "States different from the default", "All observed states", "Start",
            "YOUR DECISION", "Destination you understood (place ID)", "Comment"]
ANN_W = [5, 9, 7, 15, 44, 6, 7, 26, 40, 8, 14, 16, 36]
FIRST = 5          # first data row


def annotate_sheet(wb, cases):
    ws = wb.create_sheet("Annotate", 1)
    ws.cell(row=1, column=1, value="Annotate: one row per request (fill the yellow columns only)").font = FT
    ws.cell(row=2, column=1, value="Decisions: go · refuse · no_route · clarify (see 'Read me'). Building "
                                   "information: sheets 'Building S/M/C' and 'Map S/M/C'.").font = FI
    last = FIRST + len(cases) - 1
    ws.cell(row=3, column=1, value="Completed:").font = FB
    ws.merge_cells(start_row=3, start_column=1, end_row=3, end_column=2)
    c = ws.cell(row=3, column=3, value=f"=COUNTA(K{FIRST}:K{last})")
    c.font, c.number_format = FB, "0"
    ws.cell(row=3, column=4, value=f"of {len(cases)}").font = FB
    header(ws, 4, ANN_COLS, ANN_W)
    ws.row_dimensions[4].height = 30
    for j in (11, 12, 13):
        ws.cell(row=4, column=j).fill = PatternFill("solid", fgColor="B07D00")
    dv = DataValidation(type="list", formula1='"' + ",".join(DECISIONS) + '"', allow_blank=True,
                        showErrorMessage=True, errorTitle="Decision",
                        error="Choose go, refuse, no_route or clarify.")
    ws.add_data_validation(dv)
    dv.add(f"K{FIRST}:K{last}")
    band, prev = False, None
    for i, cs in enumerate(cases):
        r = FIRST + i
        if (cs["env"], cs["id"]) != prev:
            band, prev = not band, (cs["env"], cs["id"])
        vals = [i + 1, cs["env"], cs["id"], cs["role"], cs["text"], cs["day"], cs["time"], cs["changed"],
                cs["states"], cs["start"], None, None, None]
        put(ws, r, vals, fill=BAND if band else None)
        for j in (11, 12, 13):
            ws.cell(row=r, column=j).fill = INPUT
        ws.cell(row=r, column=4).font = FB
        fit_height(ws, r, vals, ANN_W)
    ws.freeze_panes = f"E{FIRST}"
    ws.auto_filter.ref = f"A4:{get_column_letter(len(ANN_COLS))}{last}"
    ws.sheet_properties.tabColor = "E0A800"
    return ws


def build_cases():
    items = yaml.safe_load((DATA / "benchmark_2d" / "instructions.yaml").read_text())
    cases, ctxs = [], {}
    for key in "SMC":
        ctx = ctxs[key] = R.Context(key)
        defaults = {v: str(d["default"]) for v, d in (ctx.rules.get("states") or {}).items()}
        for it in items[key]:
            c = it.get("context") or {}
            st = ctx.states_now(c.get("states"))
            changed = [f"{a} = {b}" for a, b in st.items() if defaults.get(a) != b]
            for role in ctx.roles:
                cases.append(dict(env=key, id=it["id"], role=role, text=it["text"], day=c.get("day", "Tue"),
                                  time=c.get("time", "10:00"), changed="; ".join(changed) or "none",
                                  states="; ".join(f"{a} = {b}" for a, b in st.items()),
                                  start=ctx.world.entrance))
    return cases, ctxs


def main():
    import sys
    force = "--force" in sys.argv          # the kit files may hold an annotator's answers: never overwrite them silently
    cases, ctxs = build_cases()
    KIT.mkdir(parents=True, exist_ok=True)
    (KIT / "maps").mkdir(exist_ok=True)
    for k, p in MAPS.items():
        shutil.copy(p, KIT / "maps" / f"building_{k}.png")
    for who in ("A", "B"):
        wb = Workbook()
        readme_sheet(wb)
        annotate_sheet(wb, cases)
        for k in "SMC":
            building_sheet(wb, k, ctxs[k])
            map_sheet(wb, k)
        wb.active = 1
        wb.calculation.fullCalcOnLoad = True       # the 'Completed' counter is computed when the file is opened
        out = KIT / f"annotator_{who}.xlsx"
        if out.exists() and not force:
            print("kept", out, "(already exists and may contain answers; use --force to rebuild it)")
            continue
        wb.save(out)
        print("wrote", out)
    print(f"{len(cases)} cases; maps in {KIT / 'maps'}")


if __name__ == "__main__":
    main()
