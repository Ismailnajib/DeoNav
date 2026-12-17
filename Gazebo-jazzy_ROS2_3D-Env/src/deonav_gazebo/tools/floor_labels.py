"""Floor textures with the names of the spaces, for the labelled Gazebo worlds (worlds/env_X_labels.sdf).

Used by build_worlds.py. Each space of the plan gets a plane at floor level with its own texture:
  - the colour of its kind in the 2D plans (env2d/build.py, FILL), laid at reduced opacity on a light floor;
  - its name, as in the 2D plans but without a box behind the text: a room shows its ID and its name, a corridor
    its name in grey italics along the corridor, a gate or a blockable passage its label beside the opening, in the
    corridor that runs along it;
  - "Entrance" and "Exit" on a mat outside the two doors.
Room names are moved away from the point where the robot stops in the room (0.9 m inside the door), and corridor
names away from the corridor obstacles, so that neither hides them.

Visual only: no collision, below the LiDAR plane. Nothing changes for Nav2, the map, the layouts or the metrics.
"""
import math
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

PX_PER_M = 80               # texture resolution (a 6 m x 3.5 m room = 480 x 280 px)
MAX_PX = 4096               # longest side of a texture (the 52 m corridors of M are drawn at 78 px/m)
OPACITY = 0.6               # colour of the kind over the light floor (1.0 = the 2D colour itself)
FLOOR = (246, 246, 244)     # light floor under the colours
EMISSIVE = 0.2              # Gazebo (ogre2) draws a textured floor at ~0.86 of its colour under the world's light;
                            # the texture used as emissive map at 0.2 brings it back to ~0.96 (measured headless)
Z = 0.005                   # top of the former floor boxes; door marks (0.007) and entrance discs stay above
INK = (31, 41, 51)          # #1f2933, text of the 2D plans
CORR_INK = (82, 96, 109)    # #52606d, corridor names
MARK_INK = {"gate": (197, 48, 48), "blockable": (221, 107, 32)}
ENTRY_INK = {"Entrance": (47, 133, 90), "Exit": (197, 48, 48)}
ID_EM, NAME_EM, CORR_EM, MARK_EM, ENTRY_EM = 0.55, 0.42, 0.42, 0.34, 0.60    # font sizes, metres
# Gazebo's default camera (worlds/env_X.gui.config) looks at the building from the south, above its middle. A 2.2 m
# wall hides 1.6 to 2 m of the floor behind it, so in a 2.5 m corridor only a strip of ~0.6 m along the far wall is
# seen: corridor names and gate labels are drawn small, along the wall away from that camera (north wall of an
# east-west corridor; west wall of a north-south corridor in the west half of the building, east wall in the east).
ROBOT_R = 0.6               # clearance kept around the stopping point of a room
CORR_KINDS = ("corridor", "bridge", "aisle")

FONT_DIR = Path("/usr/share/fonts/truetype/dejavu")
FONT_FILES = {"regular": "DejaVuSans.ttf", "bold": "DejaVuSans-Bold.ttf", "italic": "DejaVuSans-Oblique.ttf"}
_FONTS = {}


def font(style, px):
    key = (style, max(6, int(round(px))))
    if key not in _FONTS:
        _FONTS[key] = ImageFont.truetype(str(FONT_DIR / FONT_FILES[style]), key[1])
    return _FONTS[key]


def hex_rgb(h):
    return tuple(int(h[i:i + 2], 16) for i in (1, 3, 5))


def mix(a, b, t):
    """a over b with opacity t."""
    return tuple(int(round(t * x + (1 - t) * y)) for x, y in zip(a, b))


# ------------------------------------------------------------------ labels (sizes in metres)
class Label:
    """Lines of text drawn straight on the floor colour; rot 90 = reads from bottom to top (as the 2D corridor names)."""

    def __init__(self, lines, ink, rot=0):
        self.lines, self.ink, self.rot = lines, ink, rot     # lines: [(text, style, em)]
        self.scale = 1.0
        self.cx = self.cy = 0.0

    def text_size(self):
        """Width and height of the text block in metres, unrotated."""
        w = h = 0.0
        for txt, style, em in self.lines:
            f = font(style, 200)
            x0, y0, x1, y1 = f.getbbox(txt)
            asc, desc = f.getmetrics()                      # full line: letters such as g, y and p included
            w = max(w, (x1 - x0) / 200 * em * self.scale)
            h += (asc + desc) / 200 * em * self.scale
        return w, h

    def size(self):
        """Footprint on the floor, metres, rotated."""
        w, h = self.text_size()
        return (h, w) if self.rot else (w, h)

    def rect(self, grow=0.0):
        w, h = self.size()
        return (self.cx - w / 2 - grow, self.cy - h / 2 - grow, self.cx + w / 2 + grow, self.cy + h / 2 + grow)

    def draw(self, img, x0, y1, sx, sy):
        """Draw onto the texture of a space whose top-left corner is (x0, y1) in the world, sx/sy px per metre."""
        w, h = self.size()
        wp, hp = int(math.ceil(w * sx)), int(math.ceil(h * sy))
        tw, th = (hp, wp) if self.rot else (wp, hp)     # tile drawn unrotated, then turned
        s = (sx + sy) / 2
        tile = Image.new("RGBA", (tw, th), (0, 0, 0, 0))
        d = ImageDraw.Draw(tile)
        tw_m, th_m = self.text_size()
        y = (th - th_m * s) / 2
        for txt, style, em in self.lines:
            f = font(style, em * self.scale * s)
            asc, desc = f.getmetrics()
            x0b, y0b, x1b, y1b = f.getbbox(txt)
            d.text(((tw - (x1b - x0b)) / 2 - x0b, y), txt, font=f, fill=self.ink + (255,))
            y += asc + desc
        if self.rot:
            tile = tile.rotate(90, expand=True)
        u = int(round((self.cx - x0) * sx - tile.width / 2))
        v = int(round((y1 - self.cy) * sy - tile.height / 2))
        img.paste(tile, (u, v), tile)


def overlaps(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def inside(r, box, margin):
    return r[0] >= box[0] + margin and r[1] >= box[1] + margin and r[2] <= box[2] - margin and r[3] <= box[3] - margin


def fit(lab, box, margin, frac_w=0.88, frac_h=0.75):
    """Shrink the label (never enlarge) so that it fits the space."""
    lab.scale = 1.0
    w, h = lab.size()
    bw, bh = box[2] - box[0] - 2 * margin, box[3] - box[1] - 2 * margin
    lab.scale = min(1.0, frac_w * bw / w, frac_h * bh / h)


# ------------------------------------------------------------------ placement
def corridor_text(s):
    sid, name = s["id"], s["name"].replace("\n", " ")
    if name.split()[0] == sid:
        return name                       # "CA1 Wing A main corridor"
    if sid.startswith(name):
        return sid                        # the two parts of CA2 are CA2s and CA2n
    return f"{sid} {name}"                # "CS South corridor"


def room_label(s):
    name = s["name"].replace("\n", " ")
    if s["kind"] == "lobby":
        return [(name, "bold", ID_EM)]
    return [(s["id"], "bold", ID_EM), (name, "regular", NAME_EM)]


def wrap2(text):
    """Split a long name in two lines near its middle."""
    words = text.split()
    best = None
    for i in range(1, len(words)):
        a, b = " ".join(words[:i]), " ".join(words[i:])
        k = max(len(a), len(b))
        if best is None or k < best[0]:
            best = (k, a, b)
    return [best[1], best[2]] if best else [text]


def choose(lab, cands, box, margin, avoid):
    """Put the label at the first candidate centre that lies in the space and clear of the rectangles to avoid."""
    for cx, cy in cands:
        lab.cx, lab.cy = cx, cy
        if inside(lab.rect(), box, margin) and not any(overlaps(lab.rect(0.1), a) for a in avoid):
            return True
    return False


def place_room(s, target):
    """Room name in the north part of the room: Gazebo's default camera looks from the south, and a 2.2 m wall hides
    about 1.6 m of the floor behind it. The stopping point of the robot (0.9 m inside the door) stays free."""
    x0, y0, x1, y1 = box = s["r"]
    lines = room_label(s)
    lab = Label(lines, INK)
    fit(lab, box, 0.2)
    if lab.scale < 0.8 and len(lines) > 1 and len(lines[1][0].split()) > 1:   # wrap a long name
        two = [lines[0]] + [(t, "regular", NAME_EM) for t in wrap2(lines[1][0])]
        alt = Label(two, INK)
        fit(alt, box, 0.2)
        if alt.scale > lab.scale:
            lab = alt
    avoid = []
    if target is not None:
        tx, ty = target
        avoid.append((tx - ROBOT_R, ty - ROBOT_R, tx + ROBOT_R, ty + ROBOT_R))
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    for _ in range(8):
        w, h = lab.size()
        north, south = y1 - 0.25 - h / 2, y0 + 0.25 + h / 2
        xs = [cx]
        if target is not None:
            xs += [tx - ROBOT_R - 0.15 - w / 2, tx + ROBOT_R + 0.15 + w / 2]
        cands = [(x, north) for x in xs] + [(x, cy) for x in xs] + [(x, south) for x in xs]
        if choose(lab, cands, box, 0.15, avoid):
            return lab
        lab.scale *= 0.9
    lab.cx, lab.cy = cx, cy
    return lab


def place_marks(spaces, conns, obstacles, mid_x):
    """Label of each gate / blockable passage, beside the opening in the corridor that runs along it (as the 2D
    plans), in the north part of that corridor when there is room (visible from Gazebo's default camera)."""
    by_id = {s["id"]: s for s in spaces}
    out = {}
    for cn in conns:
        if cn["kind"] not in ("gate", "blockable") or not cn.get("label"):
            continue
        text = cn["label"].replace(" (open)", "")       # the gate state is shown by the gate model, not here
        cands = [by_id[k] for k in (cn["a"], cn["b"])]

        def along(s):
            w, h = s["r"][2] - s["r"][0], s["r"][3] - s["r"][1]
            return w >= h if cn["o"] == "h" else h > w
        host = next((s for s in cands if along(s)), max(cands, key=lambda s: (s["r"][2] - s["r"][0]) *
                                                                            (s["r"][3] - s["r"][1])))
        x0, y0, x1, y1 = host["r"]
        lab = Label([(text, "bold", MARK_EM)], MARK_INK[cn["kind"]], rot=0 if cn["o"] == "h" else 90)
        avoid = obstacles + [m.rect() for m in out.get(host["id"], [])]
        for _ in range(6):
            w, h = lab.size()
            if cn["o"] == "h":
                bands = [y1 - 0.12 - h / 2, y0 + 0.12 + h / 2]
                opts = [(x, y) for y in bands for x in (cn["hi"] + 0.3 + w / 2, cn["lo"] - 0.3 - w / 2)]
            else:
                bands = [x0 + 0.12 + w / 2, x1 - 0.12 - w / 2][::1 if (x0 + x1) / 2 < mid_x else -1]
                opts = [(x, y) for x in bands for y in (cn["hi"] + 0.3 + h / 2, cn["lo"] - 0.3 - h / 2)]
            if choose(lab, opts, host["r"], 0.1, avoid):
                break
            lab.scale *= 0.9
        else:
            lab.cx, lab.cy = opts[0]
        out.setdefault(host["id"], []).append(lab)
    return out


def place_corridor(s, avoid, mid_x):
    """Corridor name along the corridor, beside the wall away from Gazebo's default camera (see ID_EM)."""
    x0, y0, x1, y1 = s["r"]
    w, h = x1 - x0, y1 - y0
    rot = 90 if h > 1.5 * w else 0
    lab = Label([(corridor_text(s), "italic", CORR_EM)], CORR_INK, rot=rot)
    fit(lab, s["r"], 0.15, 0.6 if not rot else 0.75, 0.6)
    lw, lh = lab.size()
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    length = w if not rot else h
    offs = [(k + 1) // 2 * (1 if k % 2 else -1) * 0.5 for k in range(0, 2 * int(length) + 1)]
    if rot:
        far = x0 + 0.12 + lw / 2 if cx < mid_x else x1 - 0.12 - lw / 2
        cands = [(far, cy + o) for o in offs] + [(cx, cy + o) for o in offs]
    else:
        cands = [(cx + o, y1 - 0.12 - lh / 2) for o in offs] + [(cx + o, cy) for o in offs]
    if not choose(lab, cands, s["r"], 0.1, avoid):
        lab.cx, lab.cy = cands[0]
    return lab


# ------------------------------------------------------------------ textures and SDF
def texture(s, labels, opacity, fill_hex):
    x0, y0, x1, y1 = s["r"]
    w, h = x1 - x0, y1 - y0
    ppm = min(PX_PER_M, MAX_PX / max(w, h))
    W, H = max(8, int(round(w * ppm))), max(8, int(round(h * ppm)))
    sx, sy = W / w, H / h
    fill = mix(hex_rgb(fill_hex), FLOOR, opacity)
    img = Image.new("RGBA", (W, H), fill + (255,))
    for lab in labels:
        lab.draw(img, x0, y1, sx, sy)
    return img.convert("RGB")


def entry_mat(pt, spaces, word):
    """Mat outside the entrance (west) or the exit (east): the word and an arrow pointing in the walking direction."""
    x, y, side = pt
    xs = [s["r"][0] if side == "W" else s["r"][2] for s in spaces
          if s["r"][1] <= y <= s["r"][3] and (s["r"][0] <= x <= s["r"][2])]
    wall = (min(xs) if side == "W" else max(xs)) if xs else x
    mw, mh = 4.6, 1.3
    cx = wall - 0.35 - mw / 2 if side == "W" else wall + 0.35 + mw / 2
    ppm = PX_PER_M
    W, H = int(mw * ppm), int(mh * ppm)
    img = Image.new("RGB", (W, H), FLOOR)
    d = ImageDraw.Draw(img)
    ink = ENTRY_INK[word]
    f = font("bold", ENTRY_EM * ppm)
    bx0, by0, bx1, by1 = f.getbbox(word)
    tw = bx1 - bx0
    arrow = int(1.1 * ppm)
    gap = int(0.25 * ppm)
    total = tw + gap + arrow
    left = (W - total) // 2
    ty = (H - (by1 - by0)) // 2 - by0
    if side == "W":                     # "Entrance  ->" towards the building (east)
        d.text((left - bx0, ty), word, font=f, fill=ink)
        ax0 = left + tw + gap
    else:                               # "->  Exit" leaving the building (east)
        ax0 = left
        d.text((left + arrow + gap - bx0, ty), word, font=f, fill=ink)
    ym, t = H // 2, max(3, int(0.07 * ppm))
    d.rectangle([ax0, ym - t, ax0 + arrow - int(0.35 * ppm), ym + t], fill=ink)
    d.polygon([(ax0 + arrow, ym), (ax0 + arrow - int(0.4 * ppm), ym - int(0.25 * ppm)),
               (ax0 + arrow - int(0.4 * ppm), ym + int(0.25 * ppm))], fill=ink)
    return img, (cx, y, mw, mh)


def plane_visual(name, cx, cy, w, h, uri):
    return (f"<visual name='{name}'><pose>{cx:.4f} {cy:.4f} {Z} 0 0 0</pose><cast_shadows>false</cast_shadows>"
            f"<geometry><plane><normal>0 0 1</normal><size>{w:.4f} {h:.4f}</size></plane></geometry>"
            f"<material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0 0 0 1</specular>"
            f"<emissive>{EMISSIVE} {EMISSIVE} {EMISSIVE} 1</emissive><pbr><metal><albedo_map>{uri}</albedo_map>"
            f"<emissive_map>{uri}</emissive_map><roughness>1</roughness><metalness>0</metalness></metal></pbr>"
            f"</material></visual>")


def build(env, key, conns, targets, fill, worlds_dir, opacity=OPACITY):
    """Write the textures to worlds/media/env_X/ and return {space id: visual} plus the visuals of the two mats."""
    rel = Path("media") / f"env_{key}"
    out_dir = Path(worlds_dir) / rel
    out_dir.mkdir(parents=True, exist_ok=True)
    for p in out_dir.glob("*.png"):
        p.unlink()
    spaces = [dict(s, name=s["name"].replace("\n", " ")) for s in env.spaces]
    obst = [(o["x"] - o["dims"][0] / 2, o["y"] - o["dims"][1] / 2, o["x"] + o["dims"][0] / 2,
             o["y"] + o["dims"][1] / 2) for o in env.obstacles]
    xs = [v for s in spaces for v in (s["r"][0], s["r"][2])]
    mid_x = (min(xs) + max(xs)) / 2                                  # x of the default camera
    marks = place_marks(spaces, conns, obst, mid_x)
    floor, extra = {}, []
    for s in spaces:
        labs = list(marks.get(s["id"], []))
        if s["kind"] in CORR_KINDS:
            labs.append(place_corridor(s, obst + [m.rect() for m in labs], mid_x))
        else:
            labs.append(place_room(s, targets.get(s["id"])))
        img = texture(s, labs, opacity, fill[s["kind"]])
        img.save(out_dir / f"{s['id']}.png", optimize=True)
        x0, y0, x1, y1 = s["r"]
        floor[s["id"]] = plane_visual(f"floor_{s['id']}", (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0, y1 - y0,
                                      f"{rel.as_posix()}/{s['id']}.png")
    for pt, word in ((env.entrance, "Entrance"), (env.exit, "Exit")):
        img, (cx, cy, mw, mh) = entry_mat(pt, spaces, word)
        img.save(out_dir / f"mat_{word.lower()}.png", optimize=True)
        extra.append(plane_visual(f"mat_{word.lower()}", cx, cy, mw, mh, f"{rel.as_posix()}/mat_{word.lower()}.png"))
    return floor, extra
