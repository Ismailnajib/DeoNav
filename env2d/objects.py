"""Furniture and machines placed in rooms (PyRoboSim locations = static obstacles).

Placement is rule-based from the room name, keeps 1.3 m free in front of the door
wall and 0.5 m along the other walls, and at least 0.9 m between objects so the
robot can always reach the door side of every room.
"""
import yaml

# category: (dims_x, dims_y, height, colour)
CATEGORIES = {
    "desk":        (1.2, 0.6, 0.75, [0.55, 0.42, 0.30]),
    "table":       (1.2, 0.9, 0.75, [0.60, 0.45, 0.30]),
    "big_table":   (2.6, 1.2, 0.75, [0.50, 0.38, 0.26]),
    "shelf":       (2.0, 0.5, 1.80, [0.45, 0.45, 0.50]),
    "workbench":   (1.8, 0.8, 0.90, [0.40, 0.42, 0.46]),
    "server_rack": (0.6, 1.0, 2.00, [0.15, 0.15, 0.20]),
    "counter":     (2.4, 0.6, 1.00, [0.50, 0.50, 0.55]),
    "conveyor":    (6.0, 0.8, 0.90, [0.30, 0.35, 0.45]),
    "machine":     (1.6, 1.6, 1.80, [0.70, 0.45, 0.20]),
    "agv_charger": (0.8, 0.8, 0.50, [0.20, 0.55, 0.35]),
    "printer":     (0.9, 0.7, 1.20, [0.35, 0.35, 0.35]),
    "sofa":        (1.8, 0.8, 0.80, [0.45, 0.35, 0.60]),
    "cabinet":     (1.0, 0.5, 1.80, [0.50, 0.50, 0.50]),
    # corridor obstacles (narrowing, still passable)
    "bench":           (1.6, 0.5, 0.45, [0.80, 0.45, 0.15]),
    "trolley":         (1.0, 0.6, 1.00, [0.80, 0.45, 0.15]),
    "vending_machine": (0.9, 0.7, 1.80, [0.80, 0.45, 0.15]),
    "plant":           (0.6, 0.6, 1.20, [0.80, 0.45, 0.15]),
    "bin":             (0.6, 0.4, 0.90, [0.80, 0.45, 0.15]),
    "pallet":          (1.2, 0.7, 0.60, [0.80, 0.45, 0.15]),
    "cart":            (1.0, 0.5, 1.00, [0.80, 0.45, 0.15]),
}

# keyword in room name -> list of (category, rows, cols)
TEMPLATES = [
    ("cafeteria", [("table", 3, 4)]), ("coffee lounge", [("table", 2, 2)]), ("lounge", [("sofa", 2, 2)]),
    ("kitchen", [("counter", 1, 2)]), ("food storage", [("shelf", 3, 2)]),
    ("lecture hall", [("desk", 2, 3)]), ("classroom", [("desk", 2, 3)]), ("exam room", [("desk", 2, 3)]),
    ("seminar", [("big_table", 1, 1)]), ("computer lab", [("desk", 2, 3)]), ("study room", [("desk", 1, 2)]),
    ("library", [("shelf", 3, 2)]), ("meeting room", [("big_table", 1, 1)]),
    ("board room", [("big_table", 1, 1)]), ("conference hall", [("big_table", 1, 2)]),
    ("electronics lab", [("workbench", 2, 2)]), ("robotics lab", [("workbench", 2, 2)]),
    ("mechanics lab", [("workbench", 2, 2)]), ("workshop", [("workbench", 2, 2)]),
    ("maintenance", [("workbench", 1, 2)]), ("quality lab", [("workbench", 2, 2)]),
    ("server room", [("server_rack", 1, 4)]), ("electrical room", [("machine", 1, 2)]),
    ("storage", [("shelf", 3, 1)]), ("warehouse", [("shelf", 3, 2)]), ("archive", [("shelf", 3, 1)]),
    ("records", [("shelf", 3, 1)]), ("tool store", [("shelf", 3, 1)]), ("receiving", [("shelf", 2, 1)]),
    ("loading dock", [("shelf", 1, 2)]), ("assembly line", [("conveyor", 2, 1)]),
    ("robot cell", [("machine", 2, 2)]), ("agv charging", [("agv_charger", 1, 3), ("shelf", 1, 2)]),
    ("printing", [("printer", 1, 2)]), ("first-aid", [("table", 1, 1)]),
    ("control room", [("desk", 1, 3)]), ("visitor gallery", [("sofa", 1, 2)]),
    ("reception", [("counter", 1, 1)]), ("administration", [("desk", 2, 2)]),
    ("open office", [("desk", 2, 2)]), ("office", [("desk", 1, 2)]), ("registrar", [("desk", 1, 2)]),
    ("staff room", [("table", 1, 2)]), ("security office", [("desk", 1, 2)]), ("it support", [("desk", 1, 2)]),
]

DOOR_CLEAR, WALL_CLEAR, GAP = 1.3, 0.5, 0.9


def _grid(region, cat, rows, cols):
    x0, y0, x1, y1 = region
    ow, oh = CATEGORIES[cat][0], CATEGORIES[cat][1]
    w, h = x1 - x0, y1 - y0
    while cols > 0 and cols * ow + (cols - 1) * GAP > w:
        cols -= 1
    while rows > 0 and rows * oh + (rows - 1) * GAP > h:
        rows -= 1
    if rows == 0 or cols == 0:
        return []
    gx = (w - cols * ow) / (cols + 1)
    gy = (h - rows * oh) / (rows + 1)
    out = []
    for i in range(rows):
        for j in range(cols):
            cx = x0 + gx * (j + 1) + ow * j + ow / 2
            cy = y0 + gy * (i + 1) + oh * i + oh / 2
            out.append((cx, cy))
    return out


def place(env):
    objs = []
    for sp in env.spaces:
        if sp["kind"] in ("corridor", "lobby", "bridge", "aisle"):
            continue
        name = sp["name"].lower().replace("\n", " ")
        tpl = next((t for k, t in TEMPLATES if k in name), None)
        if tpl is None:
            continue
        x0, y0, x1, y1 = sp["r"]
        reg = [x0 + WALL_CLEAR, y0 + WALL_CLEAR, x1 - WALL_CLEAR, y1 - WALL_CLEAR]
        for side in sp["doors"]:
            if side == "N":
                reg[3] = y1 - DOOR_CLEAR
            if side == "S":
                reg[1] = y0 + DOOR_CLEAR
            if side == "E":
                reg[2] = x1 - DOOR_CLEAR
            if side == "W":
                reg[0] = x0 + DOOR_CLEAR
        # several templates share the region: split it along its longer side
        parts = len(tpl)
        regions = []
        for k in range(parts):
            if (reg[2] - reg[0]) >= (reg[3] - reg[1]):
                step = (reg[2] - reg[0]) / parts
                regions.append((reg[0] + k * step, reg[1], reg[0] + (k + 1) * step, reg[3]))
            else:
                step = (reg[3] - reg[1]) / parts
                regions.append((reg[0], reg[1] + k * step, reg[2], reg[1] + (k + 1) * step))
        n = 1
        for (cat, rows, cols), rg in zip(tpl, regions):
            for cx, cy in _grid(rg, cat, rows, cols):
                objs.append(dict(id=f"{sp['id']}.{cat}{n}", category=cat, room=sp["id"], x=round(cx, 2),
                                 y=round(cy, 2), dims=CATEGORIES[cat][:2]))
                n += 1
    return objs


def write_metadata(path):
    meta = {}
    for cat, (dx, dy, hgt, col) in CATEGORIES.items():
        meta[cat] = {"footprint": {"type": "box", "dims": [dx, dy], "height": hgt},
                     "nav_poses": [{"position": {"x": 0.0, "y": -(dy / 2 + 0.45)},
                                    "rotation_eul": {"yaw": 1.5708}}],
                     "locations": [{"name": "surface", "footprint": {"type": "parent", "padding": 0.05}}],
                     "color": col}
    with open(path, "w") as f:
        yaml.safe_dump(meta, f, sort_keys=False)
    return path
