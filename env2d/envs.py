"""Phase 1 environments: S (simple+), M (medium), C (complex + central hub).

One description per environment is used to (1) draw the 2D plan, (2) build the
PyRoboSim world (rooms, corridors, doors as short hallways), (3) export a
topology JSON that seeds the ontology individuals.
"""
import json

CORR_KINDS = {"corridor", "lobby", "bridge", "aisle"}



# ----------------------------------------------------------------------
# Shared room vocabulary (same word for the same kind of room in S, M, C)
# Access information is NOT written in the name: it is the room kind
# (restricted / public) and the rules of the ontology.
# ----------------------------------------------------------------------
NAME_SYNONYMS = {"Loading dock": "Loading bay", "Printing room": "Printer room"}
NUMBERED = ("Meeting room", "Computer lab", "Lecture hall", "Workshop", "Warehouse")
ROOM_TYPE = {
    "Office": "Office", "Open office": "Office", "Professor office": "Office", "Registrar": "Office",
    "HR office": "Office", "Finance office": "Office", "Security office": "Office", "IT support": "Office",
    "Administration": "Administration", "Dean's office": "Administration", "Vice dean office": "Administration",
    "Records room": "Administration", "Archive": "Administration", "Reception": "Reception",
    "Meeting room": "MeetingRoom", "Board room": "MeetingRoom", "Conference hall": "MeetingRoom",
    "Classroom": "Classroom", "Seminar room": "Classroom", "Exam room": "Classroom", "Lecture hall": "LectureHall",
    "Computer lab": "Laboratory", "Electronics lab": "Laboratory", "Robotics lab": "Laboratory",
    "Mechanics lab": "Laboratory", "Quality lab": "Laboratory",
    "Library": "Library", "Study room": "Library",
    "Cafeteria": "Cafeteria", "Main cafeteria": "Cafeteria", "Staff dining room": "Cafeteria",
    "Student lounge": "Lounge", "Coffee lounge": "Lounge", "Staff room": "Lounge",
    "Kitchen": "Kitchen", "Restroom": "Restroom", "First-aid room": "FirstAid", "Printer room": "PrintRoom",
    "Storage": "Storage", "Food storage": "Storage", "Cleaning store": "Storage", "Tool store": "Storage",
    "Warehouse": "Storage", "Receiving": "Storage", "Loading bay": "Storage", "Shipping area": "Storage",
    "Packaging": "Storage", "AGV charging and material store": "Storage",
    "Workshop": "Workshop", "Maintenance": "Workshop", "Maintenance bay": "Workshop",
    "Server room": "ServerRoom", "Electrical room": "ServerRoom",
    "Assembly line": "FactoryCell", "Robot cell": "FactoryCell", "Control room": "FactoryCell",
    "Visitor gallery": "Gallery",
}


def normalize_name(name):
    import re as _re
    n = name.replace("\n", " ")
    n = _re.sub(r"\s*\(.*?\)", "", n).strip()          # drop access notes such as "(Staff)"
    n = " ".join(n.split())
    for base in NUMBERED:                                  # "Meeting room C" -> "Meeting room"
        if _re.fullmatch(_re.escape(base) + r" (?:[A-E]|\d)", n):
            n = base
    return NAME_SYNONYMS.get(n, n)


class Env:
    def __init__(self, key, title, subtitle):
        self.key, self.title, self.subtitle = key, title, subtitle
        self.spaces = []          # dict(id, name, r=(x0,y0,x1,y1), kind, doors=[sides])
        self.special = {}         # junction id -> label (e.g. fire door)
        self.blockable = {}       # junction id -> label of the obstacle that may block it (LiDAR state)
        self.obstacles = []       # narrowing obstacles placed in corridors (still passable)
        self.entrance = None      # (x, y, direction)
        self.exit = None
        self.notes = []

    def room(self, sid, name, r, kind="room", doors="E"):
        name = normalize_name(name)
        if name not in ROOM_TYPE:
            raise ValueError(f"{sid}: room name '{name}' is not in the shared vocabulary ROOM_TYPE")
        self.spaces.append(dict(id=sid, name=name, r=r, kind=kind, doors=list(doors), room_type=ROOM_TYPE[name]))

    def corr(self, sid, name, r, kind="corridor"):
        self.spaces.append(dict(id=sid, name=name, r=r, kind=kind, doors=[]))

    OBSTACLE_DIMS = {"bench": (1.6, 0.5), "trolley": (1.0, 0.6), "vending_machine": (0.9, 0.7),
                     "plant": (0.6, 0.6), "bin": (0.6, 0.4), "pallet": (1.2, 0.7), "cart": (1.0, 0.5)}

    def obstacle(self, oid, label, corridor, t, side, cat):
        """Narrowing obstacle against one wall of a corridor, kept >= 1.3 m away from doors and junctions."""
        sp = next(x for x in self.spaces if x["id"] == corridor)
        x0, y0, x1, y1 = sp["r"]
        horiz = (x1 - x0) >= (y1 - y0)
        L, Wd = self.OBSTACLE_DIMS[cat]
        dx, dy = (L, Wd) if horiz else (Wd, L)
        doors, juncs = self.connections()
        stops = []
        wall = (y0 if side == "lo" else y1) if horiz else (x0 if side == "lo" else x1)
        for d in doors + juncs:
            if corridor not in (d["a"], d["b"]):
                continue
            if (d["o"] == "h") == horiz:            # opening in a long wall: only the obstacle's own wall matters
                if abs(d["c"] - wall) < 1e-6:
                    stops.append(d["m"])
            # openings in the end walls are covered by the 0.8 m end margin
        a, b = (x0, x1) if horiz else (y0, y1)
        want = a + t * (b - a)
        cand = sorted((abs(k - want), k) for k in [want + 0.25 * i for i in range(-80, 81)])
        for _, k in cand:
            if a + L / 2 + 0.8 <= k <= b - L / 2 - 0.8 and all(abs(k - q) >= L / 2 + 1.3 for q in stops):
                break
        else:
            raise ValueError(f"{oid}: no free place in {corridor}")
        off = 0.3 + 0.15 + (Wd / 2)
        if horiz:
            x, y = k, (y0 + off if side == "lo" else y1 - off)
        else:
            x, y = (x0 + off if side == "lo" else x1 - off), k
        self.obstacles.append(dict(id=oid, label=label, category=cat, corridor=corridor,
                                   x=round(x, 2), y=round(y, 2), dims=[dx, dy]))

    # ---------- topology ----------
    @staticmethod
    def edge(r, side):
        x0, y0, x1, y1 = r
        return {"S": ("h", y0, x0, x1), "N": ("h", y1, x0, x1),
                "W": ("v", x0, y0, y1), "E": ("v", x1, y0, y1)}[side]

    OPP = {"N": "S", "S": "N", "E": "W", "W": "E"}

    def find_neighbor(self, sp, side, m):
        o, c, _, _ = self.edge(sp["r"], side)
        for other in self.spaces:
            if other is sp:
                continue
            o2, c2, a2, b2 = self.edge(other["r"], self.OPP[side])
            if o2 == o and abs(c2 - c) < 1e-6 and a2 + 0.3 < m < b2 - 0.3:
                return other
        return None

    def connections(self):
        """Doors (room -> neighbour) and junctions (corridor <-> corridor)."""
        doors, junctions = [], []
        for sp in self.spaces:
            for side in sp["doors"]:
                o, c, a, b = self.edge(sp["r"], side)
                m = (a + b) / 2
                nb = self.find_neighbor(sp, side, m)
                if nb is None:
                    raise ValueError(f"{self.key}: door {sp['id']}:{side} has no neighbour")
                doors.append(dict(id=f"D-{sp['id']}-{nb['id']}", a=sp["id"], b=nb["id"], o=o, c=c, m=m,
                                  side=side, width=1.0))
        cor = [s for s in self.spaces if s["kind"] in CORR_KINDS]
        for i, s1 in enumerate(cor):
            for s2 in cor[i + 1:]:
                for side in "NSEW":
                    o, c, a, b = self.edge(s1["r"], side)
                    o2, c2, a2, b2 = self.edge(s2["r"], self.OPP[side])
                    if o == o2 and abs(c - c2) < 1e-6:
                        lo, hi = max(a, a2), min(b, b2)
                        if hi - lo >= 1.0:
                            jid = f"J-{s1['id']}-{s2['id']}"
                            junctions.append(dict(id=jid, a=s1["id"], b=s2["id"], o=o, c=c, m=(lo + hi) / 2,
                                                  side=side, width=min(2.0, hi - lo - 0.4), lo=lo, hi=hi,
                                                  label=self.special.get(jid) or self.blockable.get(jid),
                                                  blockable=jid in self.blockable))
        return doors, junctions

    def to_json(self):
        doors, junctions = self.connections()
        return dict(
            environment=self.key, title=self.title,
            spaces=[dict(id=s["id"], name=s["name"].replace("\n", " "), kind=s["kind"],
                         polygon=[[s["r"][0], s["r"][1]], [s["r"][2], s["r"][1]], [s["r"][2], s["r"][3]],
                                  [s["r"][0], s["r"][3]]],
                         centroid=[(s["r"][0] + s["r"][2]) / 2, (s["r"][1] + s["r"][3]) / 2],
                         category="corridor" if s["kind"] in CORR_KINDS else "room",
                         restricted=s["kind"] == "restricted", public=s["kind"] in ("public", "lobby"),
                         room_type=s.get("room_type"))
                    for s in self.spaces],
            doors=[dict(id=d["id"], connects=[d["a"], d["b"]],
                        center=[d["m"], d["c"]] if d["o"] == "h" else [d["c"], d["m"]], width=d["width"],
                        can_close=True) for d in doors],
            junctions=[dict(id=j["id"], connects=[j["a"], j["b"]],
                            center=[j["m"], j["c"]] if j["o"] == "h" else [j["c"], j["m"]],
                            width=round(j["width"], 2),
                            kind="blockable" if j["blockable"] else ("gate" if j["label"] else "open"),
                            label=j["label"], can_close=bool(j["label"])) for j in junctions],
            obstacles=self.obstacles,
            entrance=self.entrance, exit=self.exit, notes=self.notes)


# ======================================================================
# S+ : Simple level, enriched
# ======================================================================
def env_s():
    e = Env("S", "S — Simple+: Office wing with three corridor links",
            "12 rooms · 5 corridors (west, middle and east links) · 1 fire door · 4 corridor obstacles (1 may block) · "
            "3 roles (Visitor, Student, Staff)")
    cw = 2.5
    e.corr("CS", "South corridor", (0, 0, 26, cw))
    e.corr("CN", "North corridor", (0, 10, 26, 10 + cw))
    e.corr("CW", "West link", (0, cw, cw, 10))
    e.corr("CE", "East link", (26 - cw, cw, 26, 10))
    # middle block: S-05 | S-06 | CM (new middle link) | S-07 | S-08
    e.room("S-05", "Open office", (cw, cw, 7.25, 10), "room", "NS")
    e.room("S-06", "Meeting room", (7.25, cw, 12, 10), "room", "E")
    e.corr("CM", "Middle link", (12, cw, 14, 10))
    e.room("S-07", "Electronics lab\n(Staff, Students\nin lab hours)", (14, cw, 18.75, 10), "restricted", "W")
    e.room("S-08", "Storage", (18.75, cw, 23.5, 10), "room", "S")
    top = [("S-01", "Reception", "room"), ("S-02", "Office", "room"),
           ("S-03", "Administration\n(Staff)", "restricted"), ("S-04", "Server room\n(Staff)", "restricted")]
    bot = [("S-09", "Cafeteria\n(public)", "public"), ("S-10", "Restroom", "room"),
           ("S-11", "Workshop\n(Staff)", "restricted"), ("S-12", "Classroom", "room")]
    bx = [0, 6.5, 13, 19.5, 26]
    for i, (sid, nm, k) in enumerate(top):
        e.room(sid, nm, (bx[i], 10 + cw, bx[i + 1], 15 + cw), k, "S")
    for i, (sid, nm, k) in enumerate(bot):
        e.room(sid, nm, (bx[i], -5, bx[i + 1], 0), k, "N")
    e.special["J-CN-CE"] = "Fire door FD-1 (open)"
    e.blockable["J-CS-CM"] = "B1 cleaning cart (may block)"
    e.obstacle("O1", "Bench", "CS", 0.30, "lo", "bench")
    e.obstacle("O2", "Delivery trolley", "CN", 0.60, "hi", "trolley")
    e.obstacle("O3", "Vending machine", "CE", 0.30, "hi", "vending_machine")
    e.entrance = (0.6, 1.25, "W")
    e.exit = (25.4, 11.25, "E")
    e.notes = ["Three links (west, middle, east) join the north and south corridors, so requests such as "
               "'go to S-04 and avoid the middle link' always have an alternative.",
               "S-06 and S-07 open onto the middle link; S-05 keeps two doors and can be crossed.",
               "Closing FD-1 forces the robot to reach the exit through the west link.",
               "Suggested time window: the electronics lab is open to students 08:00-18:00 only."]
    return e


# ======================================================================
# M : Medium level (unchanged layout)
# ======================================================================
def env_m():
    e = Env("M", "M — Medium+: Department floor with a corridor loop",
            "40 rooms · ring corridor + 2 middle corridors + lobby · duplicate room names (ambiguity) · 1 fire door · "
            "8 corridor obstacles (3 may block) · 4 roles")
    cw, rh, W = 2.5, 4.5, 52.0
    y_cs, y_mid, y_cn = 0.0, cw, cw + 2 * rh          # CS 0..2.5, middle block 2.5..11.5, CN 11.5..14
    y_top = y_cn + cw                                   # north row starts at 14
    # ring + middle corridors
    e.corr("CS", "South corridor", (0, y_cs, W, cw))
    e.corr("CN", "North corridor", (0, y_cn, W, y_top))
    e.corr("CW", "West link", (0, y_mid, cw, y_cn))
    e.corr("CE", "East link", (W - cw, y_mid, W, y_cn))
    e.corr("CM1", "Middle corridor 1", (17, y_mid, 19.5, y_cn))
    e.corr("CM2", "Middle corridor 2", (32.5, y_mid, 35, y_cn))
    e.corr("LOBBY", "Lobby", (-6, 3.0, 0, 11.0), kind="lobby")

    def row(ids_names, x0, x1, y0, y1, door):
        n = len(ids_names)
        w = (x1 - x0) / n
        for i, item in enumerate(ids_names):
            sid, nm, kind = item[0], item[1], item[2] if len(item) > 2 else "room"
            d = item[3] if len(item) > 3 else door
            e.room(sid, nm, (x0 + i * w, y0, x0 + (i + 1) * w, y1), kind, d)

    # north row (doors S to the north corridor)
    row([("M-01", "Office"), ("M-02", "Office"), ("M-03", "Meeting room"), ("M-04", "Office"),
         ("M-05", "Staff room"), ("M-06", "Printer room"), ("M-07", "Office"), ("M-08", "Office"),
         ("M-09", "Administration", "restricted"), ("M-10", "Dean's office", "restricted"),
         ("M-11", "Server room", "restricted")], 0, W, y_top, y_top + rh, "S")
    # middle block A (between west link and middle corridor 1)
    row([("M-12", "Cafeteria", "public"), ("M-13", "Kitchen"), ("M-14", "Restroom")], cw, 17, y_mid, y_mid + rh, "S")
    row([("M-15", "Study room"), ("M-16", "Study room"), ("M-17", "Meeting room")], cw, 17, y_mid + rh, y_cn, "N")
    # middle block B (between the two middle corridors)
    row([("M-18", "Lecture hall"), ("M-19", "Classroom"), ("M-20", "Classroom", "room", "SE")],
        19.5, 32.5, y_mid, y_mid + rh, "S")
    row([("M-21", "Computer lab"), ("M-22", "Computer lab"), ("M-23", "Library", "public", "NE")],
        19.5, 32.5, y_mid + rh, y_cn, "N")
    # middle block C (between middle corridor 2 and the east link)
    row([("M-24", "Classroom", "room", "SW"), ("M-25", "Classroom"), ("M-26", "Seminar room")],
        35, W - cw, y_mid, y_mid + rh, "S")
    row([("M-27", "Office"), ("M-28", "Office"), ("M-29", "Printer room")], 35, W - cw, y_mid + rh, y_cn, "N")
    # south row (doors N to the south corridor)
    row([("M-30", "Storage"), ("M-31", "Restroom"), ("M-32", "Meeting room"), ("M-33", "Office"),
         ("M-34", "Electronics lab"), ("M-35", "Computer lab"), ("M-36", "Workshop", "restricted"),
         ("M-37", "Robotics lab", "restricted"), ("M-38", "Warehouse", "restricted"), ("M-39", "Storage"),
         ("M-40", "Loading bay", "restricted")], 0, W, -rh, 0, "N")
    e.special["J-CN-CE"] = "Fire door FD-2 (open)"
    e.blockable["J-CS-CM2"] = "B1 cleaning cart (may block)"
    e.blockable["J-CN-CM1"] = "B2 delivery trolley (may block)"
    e.blockable["J-CS-CW"] = "B3 maintenance ladder (may block)"
    e.obstacle("O1", "Bench", "CS", 0.30, "lo", "bench")
    e.obstacle("O2", "Bin", "CS", 0.80, "hi", "bin")
    e.obstacle("O3", "Plant", "CN", 0.40, "hi", "plant")
    e.obstacle("O4", "Delivery trolley", "CN", 0.75, "lo", "trolley")
    e.obstacle("O5", "Vending machine", "LOBBY", 0.15, "lo", "vending_machine")
    e.entrance = (-5.4, 7.0, "W")
    e.exit = (W - 0.6, y_cs + cw / 2, "E")
    e.notes = ["The corridors form loops (ring + two middle corridors), so most rooms have two or more routes.",
               "Duplicate names on purpose: 8 Office, 3 Meeting room, 4 Classroom, 3 Computer lab, 2 Restroom, "
               "2 Study room, 2 Printer room, 2 Storage, and two corridors called 'Middle corridor'.",
               "M-20, M-23 and M-24 have two doors (a corridor door and a middle-corridor door)."]
    return e


# ======================================================================
# C+ : Complex level with a central hub (cafeteria + smart factory)
# ======================================================================
def env_c():
    e = Env("C", "C — Complex+: Faculty building, rectangular, with a central hub",
            "79 rooms · 2 wings + central hub (food court, smart factory) · 19 corridor spaces · 2 gates · "
            "16 corridor obstacles (6 may block) · 6 roles")
    rh, cw = 3.5, 2.5
    restricted = {"A-13", "A-14", "A-16", "A-28", "B-02", "B-05", "B-06", "B-07", "B-17", "B-19",
                  "B-20", "B-21", "B-22", "B-23", "B-28"}
    public = {"A-17", "A-18", "A-19", "B-01", "B-03", "B-24", "B-25", "B-26", "B-27"}

    def wing(prefix, xoff, cols, cnames):
        n = 1
        for x0, x1, door, ntop, nbot, names in cols:
            k = 0
            for j in range(ntop):
                sid = f"{prefix}-{n:02d}"
                kind = "restricted" if sid in restricted else ("public" if sid in public else "room")
                yt = cw + ntop * rh - j * rh
                e.room(sid, names[k], (xoff + x0, yt - rh, xoff + x1, yt), kind, door)
                n += 1
                k += 1
            for j in range(nbot):
                sid = f"{prefix}-{n:02d}"
                kind = "restricted" if sid in restricted else ("public" if sid in public else "room")
                yt = -j * rh
                e.room(sid, names[k], (xoff + x0, yt - rh, xoff + x1, yt), kind, door)
                n += 1
                k += 1
        for (a, b), nm in zip([(6, 8), (14, 16), (22, 24)], cnames):
            e.corr(nm + "s", nm, (xoff + a, -4 * rh, xoff + b, 0))
            e.corr(nm + "n", nm, (xoff + a, cw, xoff + b, cw + 4 * rh))

    a_cols = [
        (0, 6, "E", 4, 4, ["Lecture hall 1", "Lecture hall 2", "Classroom", "Classroom", "Classroom",
                           "Classroom", "Seminar room", "Restroom"]),
        (8, 14, "E", 4, 4, ["Computer lab 1", "Computer lab 2", "Computer lab 3", "Electronics lab",
                            "Robotics lab", "Mechanics lab", "Storage", "Server room"]),
        (16, 22, "E", 4, 3, ["Library", "Study room", "Study room", "Meeting room A", "Meeting room B",
                             "Office", "Office"]),
        (24, 30, "W", 4, 3, ["Office", "Office", "Office", "Office", "Professor office", "Staff room",
                             "Restroom"]),
    ]
    b_cols = [
        (0, 6, "E", 4, 4, ["Cafeteria", "Kitchen", "Coffee lounge", "Restroom", "Workshop 1",
                           "Workshop 2", "Tool store", "Loading dock"]),
        (8, 14, "E", 4, 4, ["Warehouse 1", "Warehouse 2", "Receiving", "Maintenance", "Electrical room",
                            "Security office", "Storage", "Restroom"]),
        (16, 22, "E", 4, 3, ["Administration", "Registrar", "HR office", "Finance office", "Dean's office",
                             "Vice dean office", "Board room"]),
        (24, 30, "W", 4, 3, ["Meeting room C", "Meeting room D", "Meeting room E", "Conference hall",
                             "Archive", "IT support", "Restroom"]),
    ]
    HX0, HX1 = 30, 56                     # central hub between the wings
    wing("A", 0, a_cols, ["CA2", "CA3", "CA4"])
    wing("B", HX1, b_cols, ["CB2", "CB3", "CB4"])
    e.corr("CA1", "CA1 Wing A main corridor", (-1.5, 0, HX0, cw))
    e.corr("CH", "CH Hub corridor", (HX0, 0, HX1, cw), kind="bridge")
    e.corr("CB1", "CB1 Wing B main corridor", (HX1, 0, HX1 + 31.5, cw))
    # extra rooms that complete the rectangular footprint of both wings
    e.room("A-31", "Exam room", (16, -4 * rh, 22, -3 * rh), "room", "E")
    e.room("A-32", "Printing room", (24, -4 * rh, 30, -3 * rh), "room", "W")
    e.room("B-31", "Records room", (HX1 + 16, -4 * rh, HX1 + 22, -3 * rh), "restricted", "E")
    e.room("B-32", "First-aid room", (HX1 + 24, -4 * rh, HX1 + 30, -3 * rh), "room", "W")
    top, bot = cw + 4 * rh, -4 * rh             # 16.5 and -14: same as the wings
    # hub, north: food court. Kitchen opens straight onto the cafeteria; the cafeteria has
    # two public entrances (through the lounge, or from the corridor CHN).
    e.room("H-03", "Food storage\n(Staff)", (HX0, cw, 36, 9.5), "restricted", "SN")
    e.room("H-02", "Kitchen\n(Staff)", (HX0, 9.5, 36, top), "restricted", "")
    e.room("H-01", "Main cafeteria\n(public, 11:30-15:00)", (36, 6.5, 48, top), "public", "WSE")
    e.room("H-04", "Student lounge\n(public)", (36, cw, 48, 6.5), "public", "S")
    e.corr("CHN", "CHN Cafeteria corridor", (48, cw, 50, top))
    e.room("H-05", "Staff dining room", (50, 9.5, HX1, top), "room", "W")
    e.room("H-06", "Cleaning store\n(Staff)", (50, cw, HX1, 9.5), "restricted", "W")
    # hub, south: smart factory with two entrances and an inner service loop
    r3 = 4.0                                       # three factory rows above the back corridor
    e.corr("FA", "FA Factory aisle", (42, -12, 44, 0), kind="aisle")
    e.corr("CF2", "CF2 Factory service corridor", (50, -12, 52, 0), kind="aisle")
    e.corr("CFB", "CFB Factory back corridor", (HX0, bot, HX1, -12), kind="aisle")
    e.room("F-01", "Visitor gallery\n(public)", (HX0, -r3, 42, 0), "public", "E")
    e.room("F-02", "Assembly line\n(trained staff)", (HX0, -2 * r3, 42, -r3), "restricted", "E")
    e.room("F-03", "Robot cell\n(no entry while active)", (HX0, -3 * r3, 42, -2 * r3), "restricted", "ES")
    e.room("F-04", "Control room\n(Staff)", (44, -r3, 50, 0), "restricted", "WE")
    e.room("F-05", "Quality lab", (44, -2 * r3, 50, -r3), "room", "WE")
    e.room("F-06", "AGV charging and\nmaterial store", (44, -3 * r3, 50, -2 * r3), "restricted", "WE")
    e.room("F-07", "Packaging", (52, -r3, HX1, 0), "room", "W")
    e.room("F-08", "Shipping area", (52, -2 * r3, HX1, -r3), "restricted", "W")
    e.room("F-09", "Maintenance bay\n(Maintenance)", (52, -3 * r3, HX1, -2 * r3), "restricted", "W")
    e.special["J-CH-FA"] = "Factory gate (open)"
    e.special["J-CH-CF2"] = "Service gate (open)"
    for jid, lab in (("J-CH-CHN", "B1 cleaning cart"), ("J-FA-CFB", "B2 pallet"), ("J-CF2-CFB", "B3 AGV pallet"),
                     ("J-CA3n-CA1", "B4 cleaning cart"), ("J-CB3s-CB1", "B5 ladder"),
                     ("J-CB2n-CB1", "B6 delivery trolley")):
        e.blockable[jid] = lab + " (may block)"
    for oid, lab, cor, t, side, cat in (
            ("O1", "Bench", "CA1", 0.20, "lo", "bench"), ("O2", "Vending machine", "CA1", 0.70, "hi", "vending_machine"),
            ("O3", "Bench", "CB1", 0.30, "hi", "bench"), ("O4", "Plant", "CB1", 0.80, "lo", "plant"),
            ("O5", "Delivery trolley", "CH", 0.25, "lo", "trolley"), ("O6", "Vending machine", "CH", 0.60, "hi", "vending_machine"),
            ("O7", "Bin", "CHN", 0.30, "hi", "bin"), ("O8", "Bin", "FA", 0.40, "lo", "bin"),
            ("O9", "Bin", "CF2", 0.60, "hi", "bin"), ("O10", "Pallet", "CFB", 0.35, "lo", "pallet")):
        e.obstacle(oid, lab, cor, t, side, cat)
    e.entrance = (-0.9, 1.25, "W")
    e.exit = (HX1 + 30.9, 1.25, "E")
    e.notes = ["The building is now one rectangle: four rooms complete the wings (A-31, A-32, B-31, B-32) and "
               "the hub spans the same height as the wings.",
               "Food court: the kitchen opens straight onto the cafeteria and is supplied through the food "
               "storage from CH; the cafeteria has two public entrances (lounge H-04, corridor CHN).",
               "Smart factory: two entrances from CH (factory gate into FA, service gate into CF2) joined by "
               "the back corridor CFB, so closing one gate at a given time still leaves a way in.",
               "The hub corridor CH links both wings.",
               "The factory is reached only through the factory gate and the aisle FA.",
               "Machine-state rule: F-03 is forbidden while the robot cell is active (state from the "
               "factory controller), whatever the role.",
               "Time window: H-01 is open to visitors 11:30-15:00."]
    return e


ENVS = {"S": env_s, "M": env_m, "C": env_c}
