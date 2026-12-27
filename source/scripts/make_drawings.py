"""Three plain dimensioned drawings from geometry.json: placement, plate holes, wall openings. argv: design folder, output folder.
SVG only needs the standard library; the PDF and PNG copies need pymupdf."""
import json, sys
from html import escape
from pathlib import Path

NOTE = "PROVISIONAL LAYOUT - NOT FOR DRILLING OR BUILDING. Nothing was measured on the real parts; measure the box and every fitting first."
FONT = 'font-family="Arial, Helvetica, sans-serif"'


class Page:
    def __init__(self, title, width, height, shape):
        self.w, self.h, self.out = width, height, []
        self.text(10, 14, "Great Blue Heron electronics box - " + title, 6.5, bold=True); self.text(width - 10, height - 5, "layout " + shape["layout_sha256"], 2.6, "end", "#555"); self.text(10, 21, NOTE, 3.4, colour="#b3261e", bold=True)

    def text(self, x, y, s, size=3.2, anchor="start", colour="#111", bold=False, turn=0):
        self.out.append(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" {FONT} fill="{colour}" text-anchor="{anchor}"' + (' font-weight="bold"' if bold else "")
                        + (f' transform="rotate({turn} {x:.2f} {y:.2f})"' if turn else "") + f'>{escape(str(s))}</text>')

    def rect(self, x, y, w, h, fill="none", stroke="#222", width=.35, dash=None):
        self.out.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{w:.2f}" height="{h:.2f}" fill="{fill}" stroke="{stroke}" stroke-width="{width}"' + (f' stroke-dasharray="{dash}"' if dash else "") + '/>')

    def circle(self, x, y, r, fill="none", stroke="#222", width=.35):
        self.out.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="{r:.2f}" fill="{fill}" stroke="{stroke}" stroke-width="{width}"/>')

    def line(self, a, b, c, d, stroke="#222", width=.25, dash=None):
        self.out.append(f'<line x1="{a:.2f}" y1="{b:.2f}" x2="{c:.2f}" y2="{d:.2f}" stroke="{stroke}" stroke-width="{width}"' + (f' stroke-dasharray="{dash}"' if dash else "") + '/>')

    def table(self, x, y, widths, rows, size=3.2, step=5.2):
        for k, row in enumerate(rows):
            at = x
            for w, cell in zip(widths, row):
                self.text(at, y + k * step, cell, size, bold=k == 0); at += w
            self.line(x, y + k * step + 1.6, x + sum(widths), y + k * step + 1.6, "#bbb" if k else "#222", .15 if k else .35)

    def svg(self):
        return (f'<svg xmlns="http://www.w3.org/2000/svg" width="{self.w}mm" height="{self.h}mm" viewBox="0 0 {self.w} {self.h}"><rect width="{self.w}" height="{self.h}" fill="#fff"/>'
                + "".join(self.out) + "</svg>").encode()


def n(v):
    return f"{v:.2f}".rstrip("0").rstrip(".")


def axes(p, X, Y, xs, ys):
    for x in xs:
        p.line(X(x), Y(ys[0]) + 4, X(x), Y(ys[0]) + 6); p.text(X(x), Y(ys[0]) + 10, n(x), 2.8, "middle", "#555")
    for y in ys:
        p.line(X(xs[0]) - 6, Y(y), X(xs[0]) - 4, Y(y)); p.text(X(xs[0]) - 7, Y(y) + 1, n(y), 2.8, "end", "#555")


def placement(shape):
    p = Page("placement of the parts, seen from above (lid off, no wires)", 420, 530, shape); X, Y = lambda x: 215 + x, lambda y: 205 - y
    box = {o["id"]: o for o in shape["objects"]}; floor, plate = box["box:floor-shell"], box["box:plate-seat"]
    for o, look in ((floor, ("#eef0f2", "#222", .6)), (plate, ("#fafafa", "#888", .3))):
        a, b = o["world_min_mm"], o["world_max_mm"]; p.rect(X(a[0]), Y(b[1]), b[0] - a[0], b[1] - a[1], look[0], look[1], look[2])
    inside = [c for c in shape["components"] if c["id"] != "box" and abs(sum(c[k][1] for k in ("body_min_mm", "body_max_mm")) / 2) < 200]
    big = [c for c in inside if not any(w in c["id"] for w in ("contact", "plug", "wedge", "divider", "data-r"))]
    big.sort(key=lambda c: c["body_min_mm"][2]); rows = [("No.", "part", "ID", "X mm", "Y mm", "Z mm", "body size mm", "turned", "on")]
    marks = []
    for k, c in enumerate(big, 1):
        a, b = c["body_min_mm"], c["body_max_mm"]; wall = "wall" in c["mount"] or "clip" in c["mount"]
        p.rect(X(a[0]), Y(b[1]), b[0] - a[0], b[1] - a[1], "#d6e2ea" if not wall else "#efe3cd", "#234", .4)
        marks.append([X((a[0] + b[0]) / 2), Y((a[1] + b[1]) / 2), k])
        rows.append((k, c["name"], c["id"], *(f"{n(a[i])} .. {n(b[i])}" for i in range(3)), " x ".join(map(n, c["body_size_mm"])), f"{c['turn_deg']} deg", c["mount"]))
    for i, one in enumerate(marks):  # stacked parts: move the number until it stands free
        while any(abs(one[0] - o[0]) < 7 and abs(one[1] - o[1]) < 7 for o in marks[:i]):
            one[0] += 7.2
    for x, y, k in marks:
        p.circle(x, y, 3.2, "#fff", "#b3261e", .4); p.text(x, y + 1.2, k, 3.4, "middle", "#b3261e", True)
    axes(p, X, Y, (-182, -100, 0, 100, 182), (-131.5, -100, 0, 100, 131.5)); up = shape["worn_up"]
    p.text(X(0), Y(172), "Y_POS wall (hinges)" + (" - UP when worn" if up == "Y_POS" else " - down when worn" if up == "Y_NEG" else ""), 3.6, "middle", bold=True)
    p.text(X(0), Y(-176), "Y_NEG wall (latches)" + (" - UP when worn" if up == "Y_NEG" else " - down when worn" if up == "Y_POS" else ""), 3.6, "middle", bold=True)
    p.text(X(-196), Y(0), "X_NEG wall", 3.6, "middle", turn=-90, bold=True); p.text(X(200), Y(0), "X_POS wall", 3.6, "middle", turn=90, bold=True)
    p.text(12, 397, "Origin: centre of the inner floor. X right, Y towards the hinges, Z from the floor to the lid. Scale 1:1 when printed at 420 x 530 mm. Blue on the plate or a board, sand on a wall.", 3.2)
    p.table(12, 405, (9, 80, 32, 42, 42, 36, 48, 18, 60), rows, 3, 4.6); return p


def holes(shape):
    p = Page("hole positions in the mounting plate, seen from above", 420, 400, shape); X, Y = lambda x: 215 + x, lambda y: 175 - y
    pieces = [o for o in shape["objects"] if o["id"] in ("box:plate-seat", "box:plate-wing-n", "box:plate-wing-p")]
    a = [min(o["world_min_mm"][i] for o in pieces) for i in range(3)]; b = [max(o["world_max_mm"][i] for o in pieces) for i in range(3)]
    for o in pieces:  # the model leaves out the corners, where the shape of the real plate is unknown
        u, v = o["world_min_mm"], o["world_max_mm"]; p.rect(X(u[0]), Y(v[1]), v[0] - u[0], v[1] - u[1], "#f0f0f0", "none", 0)
    p.rect(X(a[0]), Y(b[1]), b[0] - a[0], b[1] - a[1], "none", "#222", .6); p.line(X(a[0]), Y(0), X(b[0]), Y(0), "#999", .2, "4 2 1 2"); p.line(X(0), Y(a[1]), X(0), Y(b[1]), "#999", .2, "4 2 1 2")
    names = {c["id"]: c["name"] for c in shape["components"]}; rows = [("No.", "part", "hole", "X mm", "Y mm", "from left plate edge", "from lower plate edge")]
    for k, s in enumerate(shape["plate_screws"], 1):
        x, y = s["x_mm"], s["y_mm"]; p.circle(X(x), Y(y), 2, "#fff", "#111", .4); p.line(X(x) - 4, Y(y), X(x) + 4, Y(y), "#111", .15); p.line(X(x), Y(y) - 4, X(x), Y(y) + 4, "#111", .15)
        p.text(X(x) + 3, Y(y) - 2.6, k, 3.6, colour="#b3261e", bold=True); rows.append((k, names.get(s["component"], s["component"]), s["hole"], n(x), n(y), n(x - a[0]), n(y - a[1])))
    axes(p, X, Y, (a[0], -100, 0, 100, b[0]), (a[1], -100, 0, 100, b[1]))
    p.text(12, 325, "Outline 364 x 263 mm by the listing; the grey area is what the model contains, the corners are unknown. Centres only. Drill sizes are not given: they depend on the screws actually bought. The 9 V converter and the fan have no hole positions in the data.", 3)
    half = (len(rows) + 1) // 2; head = rows[0]
    p.table(12, 333, (8, 64, 26, 17, 17, 33, 35), rows[:half], 3, 4.6); p.table(218, 333, (8, 64, 26, 17, 17, 33, 35), [head, *rows[half:]], 3, 4.6); return p


def walls(shape):
    p = Page("openings in the walls, seen from outside", 420, 365, shape); at = 42
    rows = [("opening", "wall", "position along the wall mm", "height above inner floor mm", "hole mm", "note")]; names = {c["id"]: c["name"] for c in shape["components"]}
    for wall in ("Y_POS", "Y_NEG", "X_POS", "X_NEG"):
        cut = [c for c in shape["cutouts"] if c["wall"] == wall]
        if not cut:
            continue
        # From outside: Y_NEG shows +X to the right, Y_POS shows +X to the left.
        sign = {"Y_NEG": 1, "Y_POS": -1, "X_POS": 1, "X_NEG": -1}[wall]; i = 0 if wall[0] == "Y" else 1; half = 182 if i == 0 else 131.5
        X, Z = lambda v: 215 + sign * v, lambda z, at=at: at + 114 - z
        p.text(215, at - 5, f"{wall} wall" + (" (UP when worn)" if wall == shape["worn_up"] else ""), 4, "middle", bold=True); p.rect(215 - half, at, 2 * half, 114, "#fafafa", "#222", .6)
        for x in (-150, -100, -50, 0, 50, 100, 150):
            if abs(x) < half:
                p.line(X(x), at + 114, X(x), at + 116); p.text(X(x), at + 119.5, n(x), 2.8, "middle", "#555")
        for z in (0, 50, 100):
            p.line(213 - half, Z(z), 215 - half, Z(z)); p.text(212 - half, Z(z) + 1, n(z), 2.8, "end", "#555")
        for c in cut:
            x, z = c["centre_mm"][i], c["centre_mm"][2]; r = c["diameter_mm"] / 2; p.circle(X(x), Z(z), r, "#fff", "#111", .5); p.line(X(x) - r - 2, Z(z), X(x) + r + 2, Z(z), "#111", .15); p.line(X(x), Z(z) - r - 2, X(x), Z(z) + r + 2, "#111", .15)
            if c["note"]:
                edge = min((float(v) for v in c["note"].replace(" mm is cut away", "").split(" x ")[1].split(" to ")), key=lambda v: abs(v - x)); h = (r * r - (edge - x) ** 2) ** .5; p.line(X(edge), Z(z - h), X(edge), Z(z + h), "#b3261e", .5)
            p.text(X(x), Z(z) - r - 7, names.get(c["for"], c["for"]), 3, "middle"); p.text(X(x), Z(z) - r - 3.5, f"dia {n(2 * r)}  at {n(x)} / {n(z)}", 2.9, "middle", "#b3261e")
            rows.append((names.get(c["for"], c["for"]), wall, n(x), n(z), "dia " + n(2 * r), c["note"]))
        at += 135
    p.text(12, at - 2, "Modelled hole sizes include no drilling allowance and come from thread sizes, shop listings or drawings, not from the parts in hand. The wall is modelled 6 mm thick, which is an estimate.", 3.2)
    p.table(12, at + 6, (62, 20, 52, 54, 26, 170), rows, 3, 4.6); return p


if __name__ == "__main__":
    folder, out = Path(sys.argv[1]), Path(sys.argv[2]); out.mkdir(parents=True, exist_ok=True); shape = json.loads((folder / "geometry.json").read_text(encoding="utf-8"))
    try:
        import pymupdf
    except ImportError:
        pymupdf = None
    for name, make in (("placement", placement), ("plate-holes", holes), ("wall-openings", walls)):
        svg = make(shape).svg(); (out / f"{name}.svg").write_bytes(svg)
        if pymupdf:
            with pymupdf.open(stream=svg, filetype="svg") as source, pymupdf.open("pdf", source.convert_to_pdf()) as sheet:
                sheet.save(out / f"{name}.pdf", garbage=3, deflate=True); sheet[0].get_pixmap(dpi=130, alpha=False).save(out / f"{name}.png")
        print(name, len(svg))
