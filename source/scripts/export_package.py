"""Turns one saved layout of the heron_layout tool into plain geometry files for other programs.

Usage (from the repository root):  python -B export_package.py <layout.json> <joint.json> <output folder>
Writes geometry.json, wires.json, the CSV tables and heron_box.glb. Lengths are millimetres, except in the GLB (metres).
The project data stays unfrozen on disk; admission happens in memory only.
"""
import csv, json, math, re, struct, sys
from collections import Counter, defaultdict
from dataclasses import replace
from pathlib import Path

sys.path.insert(0, ".")
from heron_layout import catalogue, codec, geometry as g, model as m, scene

NAMES = {
    "audio": "DFPlayer Mini (sound)", "bat": "PG16 gland, battery cable", "box": "Zulkit enclosure 400x300x180",
    "branch-block": "Fuse block, 4 branches (24 V)", "breather": "Pressure breather M12",
    "dt6p": "DT 6-way receptacle, legs (cable end)", "dt6s": "DT 6-way plug, legs (heron side)",
    "dt8p": "DT 8-way receptacle, mast (cable end)", "dt8s": "DT 8-way plug, mast (heron side)",
    "fan": "Fan 40 mm, blowing at the 24 V converter", "five": "5 V converter", "five-inline-fuse": "Inline fuse holder of the 5 V converter",
    "gnd": "Ground bar", "hv": "36 V busbar", "key": "PG16 gland, strap button cable", "leg": "PG16 gland, leg cable",
    "lvd": "Low-voltage disconnect", "main-fuse": "Main fuse", "main-holder": "Main fuse holder", "main-rail": "DIN rail of the main fuse holder",
    "mast": "PG16 gland, mast cable", "nano": "Arduino Nano ESP32", "nine": "9 V converter", "pcb": "Control perfboard",
    "sense-resistor": "Sense resistor at the 36 V busbar", "shifter-1": "Level shifter 1", "shifter-2": "Level shifter 2",
    "switch": "Main switch", "usb": "USB-C panel socket", "wg": "24 V converter",
}
BASIS = {"datasheet": "maker data sheet", "listed": "shop listing", "inferred": "derived", "unverified": "estimate",
         "conflicting": "conflicting sources", "requirement": "project requirement", "approved_decision": "user decision",
         "user_reported": "reported by user", "measured": "measured", "verified": "measured"}
COLOURS = {"red": (.75, .06, .05), "black": (.03, .03, .035), "blue": (.05, .2, .75), "yellow": (.9, .7, .05), "violet": (.4, .1, .6),
           "orange": (.95, .4, .05), "grey": (.45, .45, .47), None: (.12, .12, .12)}


def admitted():
    raw = catalogue.load_inputs(Path("data"))
    want = codec.approval_payload_sha256(raw.schema_version, (raw.catalogue_sha256, raw.schedule_sha256, raw.rules_sha256))
    return catalogue.require_freeze(replace(raw, approval=replace(raw.approval, frozen=True, payload_sha256=want))), want


def value(fact):
    return fact.value if hasattr(fact, "value") else fact


def r3(point, n=4):
    return [round(x, n) + 0. for x in point]


def matrix(frame):
    """Row-major 4x4, column vectors, millimetres: world = M * local."""
    o = g.transform(frame, (0., 0., 0.))
    axes = [[b - a for a, b in zip(o, g.transform(frame, e))] for e in ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))]
    return [[round(axes[c][r], 9) + 0. for c in range(3)] + [round(o[r], 6) + 0.] for r in range(3)] + [[0., 0., 0., 1.]]


def apply(mat, p):
    return tuple(sum(mat[r][c] * p[c] for c in range(3)) + mat[r][3] for r in range(3))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return tuple(x / n for x in v)


def ring(axis):
    side = unit(cross(axis, (1., 0., 0.) if abs(axis[0]) < .8 else (0., 1., 0.)))
    return side, cross(axis, side)


def mesh(primitive, segments=40):
    """Local vertices and outward polygons of one primitive."""
    if primitive["type"] == "box":
        a, b = primitive["min_mm"], primitive["max_mm"]
        v = [(x, y, z) for z in (a[2], b[2]) for y in (a[1], b[1]) for x in (a[0], b[0])]
        return v, [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    if primitive["type"] == "cylinder":
        a, b, r = primitive["start_mm"], primitive["end_mm"], primitive["radius_mm"]
        u, w = ring(unit(tuple(q - p for p, q in zip(a, b))))
        circle = [(math.cos(2 * math.pi * k / segments) * r, math.sin(2 * math.pi * k / segments) * r) for k in range(segments)]
        v = [tuple(c[i] + x * u[i] + y * w[i] for i in range(3)) for c in (a, b) for x, y in circle]
        n = segments
        return v, [tuple(range(n - 1, -1, -1)), tuple(range(n, 2 * n)), *((k, (k + 1) % n, n + (k + 1) % n, n + k) for k in range(n))]
    return [tuple(p) for p in primitive["vertices_mm"]], [tuple(f) for f in primitive["faces"]]


def volume_of(vertices, faces):
    return sum(sum(a * b for a, b in zip(vertices[f[0]], cross(vertices[f[k]], vertices[f[k + 1]]))) for f in faces for k in range(1, len(f) - 1)) / 6


def plain(solid):
    if isinstance(solid, m.Box):
        return {"type": "box", "min_mm": r3(solid.lo_mm), "max_mm": r3(solid.hi_mm)}
    if isinstance(solid, m.Cylinder):
        return {"type": "cylinder", "start_mm": r3(solid.a_mm), "end_mm": r3(solid.b_mm), "radius_mm": round(solid.radius_mm, 4)}
    return {"type": "convex", "vertices_mm": [r3(p) for p in solid.vertices_mm], "faces": [list(f) for f in solid.faces]}


class Facts:
    """Where the size of a volume comes from, read from the project data itself."""
    def __init__(self, folder):
        self.files = {n: json.loads((folder / n).read_text(encoding="utf-8")) for n in ("parts.json", "schedule.json")}

    def at(self, reference):
        name, _, path = reference.partition("#")
        node = self.files.get(name)
        for key in path.strip("/").split("/") if node is not None else ():
            key = key.replace("~1", "/").replace("~0", "~")
            node = node[int(key)] if isinstance(node, list) else node.get(key) if isinstance(node, dict) else None
            if node is None:
                return None
        return node

    def size(self, references):
        found = [self.at(x) for x in references if "/solid/" in x]
        found = [x for x in found if isinstance(x, dict) and "status" in x]
        status = sorted({x["status"] for x in found})
        return {"dimension_basis": [BASIS.get(s, s) for s in status], "dimension_status": status, "sources": sorted({x["source_id"] for x in found})}


def group(owner, volume, lid):
    if owner == "box":
        if volume.kind in ("reserve", "hot_zone"):
            return "Reserves"
        if "plate" in volume.key:
            return "Mounting plate"
        return "Enclosure lid" if lid else "Enclosure base"
    if volume.kind == "cutout":
        return "Cutouts"
    if volume.kind in ("reserve", "hot_zone", "bundle_lane", "mount_seat", "portal"):
        return "Reserves"
    if owner.startswith("splice:"):
        return "Splices"
    if owner.startswith(("dt6", "dt8")):
        return "DT connectors"
    if owner in ("bat", "key", "leg", "mast", "breather", "usb", "switch"):
        return "Wall fittings"
    return "Components"


def sampled(pieces, step=math.radians(4)):
    line = []
    for piece in pieces:
        n = max(1, math.ceil(piece.sweep_rad / step)) if isinstance(piece, m.Arc) else 1
        for k in range(n + 1):
            p = g.point(piece, k / n)
            if not line or math.dist(line[-1], p) > 1e-6:
                line.append(p)
    return line


def exact(piece):
    if isinstance(piece, m.Straight):
        return {"type": "line", "start_mm": r3(piece.a_mm, 6), "end_mm": r3(piece.b_mm, 6)}
    return {"type": "arc", "centre_mm": r3(piece.centre_mm, 6), "radial0": r3(piece.radial0, 9), "tangent0": r3(piece.tangent0, 9),
            "radius_mm": round(piece.radius_mm, 6), "sweep_rad": round(piece.sweep_rad, 9)}


def tube(line, radius, sides=12):
    """One closed tube around a polyline, with the section carried along without twist."""
    tangents = []
    for k in range(len(line)):
        a, b = line[max(0, k - 1)], line[min(len(line) - 1, k + 1)]
        tangents.append(unit(tuple(q - p for p, q in zip(a, b))))
    u, _ = ring(tangents[0])
    v, f = [], []
    for k, (p, t) in enumerate(zip(line, tangents)):
        along = sum(a * b for a, b in zip(u, t))
        u = unit(tuple(a - along * b for a, b in zip(u, t)))
        w = cross(t, u)
        for s in range(sides):
            x, y = math.cos(2 * math.pi * s / sides) * radius, math.sin(2 * math.pi * s / sides) * radius
            v.append(tuple(p[i] + x * u[i] + y * w[i] for i in range(3)))
        if k:
            o = (k - 1) * sides
            f += [(o + s, o + (s + 1) % sides, o + sides + (s + 1) % sides, o + sides + s) for s in range(sides)]
    last = (len(line) - 1) * sides
    return v, [tuple(range(sides - 1, -1, -1)), *f, tuple(last + s for s in range(sides))]


def glb(path, nodes, digest):
    """Binary glTF 2.0: metres, Y up; Blender turns it back to Z up on import."""
    binary, views, access, meshes, out, materials, seen = bytearray(), [], [], [], [], [], {}
    def view(payload, target):
        while len(binary) % 4:
            binary.append(0)
        views.append({"buffer": 0, "byteOffset": len(binary), "byteLength": len(payload), "target": target}); binary.extend(payload)
        return len(views) - 1
    groups = defaultdict(list)
    for name, bucket, vertices, faces, colour, extra in nodes:
        # Flat shading: every polygon owns its corners and one normal.
        P, N, I = [], [], []
        for face in faces:
            q = [(vertices[i][0] / 1000, vertices[i][2] / 1000, -vertices[i][1] / 1000) for i in face]
            n = (0., 0., 0.)
            for a, b in zip(q, q[1:] + q[:1]):
                n = tuple(x + y for x, y in zip(n, cross(a, b)))
            size = math.sqrt(sum(x * x for x in n))
            if size < 1e-14:
                continue
            base = len(P); P += q; N += [tuple(x / size for x in n)] * len(q)
            I += [i for k in range(1, len(q) - 1) for i in (base, base + k, base + k + 1)]
        if not I:
            raise ValueError(f"{name}: no surface")
        if colour not in seen:
            seen[colour] = len(materials)
            materials.append({"name": "mat_" + "_".join(f"{x:.2f}" for x in colour), "doubleSided": True,
                              "pbrMetallicRoughness": {"baseColorFactor": list(colour), "metallicFactor": .1, "roughnessFactor": .6},
                              **({"alphaMode": "BLEND"} if colour[3] < 1 else {})})
        a = view(struct.pack(f"<{len(P) * 3}f", *(x for p in P for x in p)), 34962)
        access.append({"bufferView": a, "componentType": 5126, "count": len(P), "type": "VEC3",
                       "min": [min(struct.unpack("<f", struct.pack("<f", p[i]))[0] for p in P) for i in range(3)],
                       "max": [max(struct.unpack("<f", struct.pack("<f", p[i]))[0] for p in P) for i in range(3)]})
        b = view(struct.pack(f"<{len(N) * 3}f", *(x for p in N for x in p)), 34962)
        access.append({"bufferView": b, "componentType": 5126, "count": len(N), "type": "VEC3"})
        c = view(struct.pack(f"<{len(I)}I", *I), 34963)
        access.append({"bufferView": c, "componentType": 5125, "count": len(I), "type": "SCALAR"})
        k = len(access)
        meshes.append({"name": name, "primitives": [{"attributes": {"POSITION": k - 3, "NORMAL": k - 2}, "indices": k - 1, "material": seen[colour]}]})
        groups[bucket].append(len(out)); out.append({"name": name, "mesh": len(meshes) - 1, "extras": extra})
    roots = []
    for bucket, members in groups.items():
        roots.append(len(out)); out.append({"name": bucket, "children": members})
    while len(binary) % 4:
        binary.append(0)
    doc = {"asset": {"version": "2.0", "generator": "heron-box export_package.py", "extras": {"layout_sha256": digest, "status": "provisional, not for manufacture"}}, "scene": 0, "scenes": [{"name": "heron_box", "nodes": roots}],
           "nodes": out, "meshes": meshes, "materials": materials, "accessors": access, "bufferViews": views, "buffers": [{"byteLength": len(binary)}]}
    text = json.dumps(doc, separators=(",", ":")).encode(); text += b" " * (-len(text) % 4)
    path.write_bytes(struct.pack("<III", 0x46546C67, 2, 28 + len(text) + len(binary)) + struct.pack("<II", len(text), 0x4E4F534A) + text
                     + struct.pack("<II", len(binary), 0x004E4942) + bytes(binary))


def table(path, head, rows):
    with path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f); w.writerow(head); w.writerows(rows)


def main(layout_path, joint_path, out):
    out.mkdir(parents=True, exist_ok=True)
    frozen, payload = admitted(); inputs = frozen.inputs; facts = Facts(Path("data"))
    layout = codec.decode_layout(Path(layout_path).read_bytes()); digest = codec.layout_sha256(layout); placed = scene.build_scene(inputs, layout.placement, layout.splices)
    joint = json.loads(Path(joint_path).read_text(encoding="utf-8"))
    if joint["layout_sha256"] != digest:
        raise SystemExit("joint.json belongs to another layout")
    proven = set(joint["jointly_certified"])
    schedule, spots = inputs.schedule, layout.placement.assignments
    moving = set(value(inputs.enclosure.lid_motion.moving_volume_ids)) if hasattr(inputs.enclosure.lid_motion, "moving_volume_ids") else set()

    objects, nodes = [], []
    for key, v in sorted(placed.solids.items()):
        lid = v.owner == "box" and key.split(":", 1)[1] in moving
        where, primitive, mat = group(v.owner, v, lid), plain(v.solid), matrix(v.frame)
        local, faces = mesh(primitive); world = [apply(mat, p) for p in local]
        if volume_of(world, faces) <= 0:
            faces = [tuple(reversed(f)) for f in faces]
            if volume_of(world, faces) <= 0:
                raise ValueError(f"{key}: empty or open solid")
        part = "sealed-crimp-class" if v.owner.startswith("splice:") else value(schedule.instances[v.owner].part_id)
        entry = {"id": key, "owner": v.owner, "part_id": part, "kind": v.kind, "collection": where, "moves_with_lid": lid, "primitive": primitive,
                 "matrix_world_mm": mat, "world_min_mm": r3([min(p[i] for p in world) for i in range(3)]),
                 "world_max_mm": r3([max(p[i] for p in world) for i in range(3)]), "tolerance_mm": r3(v.inflate_mm), **facts.size(v.fact_refs)}
        objects.append(entry)
        if where != "Reserves" and not key.endswith("-flat"):
            colour = {"Enclosure base": (.55, .57, .6, .35), "Enclosure lid": (.55, .57, .6, .2), "Mounting plate": (.75, .76, .78, 1.), "Cutouts": (.02, .02, .02, 1.),
                      "Splices": (.8, .25, .1, 1.), "DT connectors": (.25, .26, .28, 1.), "Wall fittings": (.1, .1, .11, 1.)}.get(where)
            if colour is None:
                colour = {"fastener": (.7, .7, .72, 1.), "lug": (.8, .6, .2, 1.), "board": (.05, .3, .12, 1.)}.get(v.kind, (.2, .33, .45, 1.))
            nodes.append((key, where, world, faces, colour, {"owner": v.owner, "part_id": part, "kind": v.kind, "dimension_basis": ", ".join(entry["dimension_basis"])}))

    def end(landing_id):
        landing, pick = schedule.landings[landing_id], spots[landing_id]
        return {"component": landing.instance_id, "terminal": pick.terminal_id, "exit": pick.exit_option_id, "slot": pick.slot, "net": landing.node_id}
    trouble = defaultdict(list)
    for item in joint["violations"]:
        pair = sorted({item["wire"], item["other_wire"] or item["blocker"]})
        for w in pair:
            trouble[w].append({"with": next((x for x in pair if x != w), item["blocker"]), "point_mm": item["point_mm"],
                               "shortfall_mm": None if item["margin_upper_mm"] is None else round(-item["margin_upper_mm"], 3), "detail": item["detail"]})
    wires = []
    for cid, d in sorted(schedule.conductors.items()):
        route = layout.routes.get(cid); colour = value(d.colour); spans = []
        for n, span in enumerate(route.spans if route else ()):
            profile = inputs.wire_profiles[span.profile_id]; line = sampled(span.pieces); od = value(profile.od_mm)
            radii = [p.radius_mm for p in span.pieces if isinstance(p, m.Arc)]
            spans.append({"id": f"wire:{cid}:{n}", "profile": span.profile_id, "awg": value(profile.awg), "outer_diameter_mm": od, "outer_diameter_basis": BASIS.get(profile.od_mm.status, profile.od_mm.status),
                          "length_mm": round(math.fsum(map(g.length, span.pieces)), 2), "min_bend_radius_mm": round(min(radii), 3) if radii else None,
                          "pieces": [exact(p) for p in span.pieces], "centerline_mm": [r3(p) for p in line]})
            good = cid in proven
            nodes.append((f"wire:{cid}:{n}", "Wires proven" if good else "Wires unresolved", *tube(line, od / 2), (*COLOURS.get(colour, (.3, .3, .3)), 1.),
                          {"wire": cid, "awg": value(profile.awg), "jointly_certified": good}))
        wires.append({"id": cid, "role": value(d.role), "colour": colour, "from": end(d.a_landing_id), "to": end(d.b_landing_id),
                      "status": "proven together" if cid in proven else "unresolved" if route else "missing", "conflicts": trouble.get(cid, []),
                      "splices": list(route.splice_ids) if route else [], "length_mm": round(math.fsum(s["length_mm"] for s in spans), 1),
                      "length_is": "route on the model; includes the piece outside the box where the wire leaves it; no working allowance", "spans": spans})

    boxes = defaultdict(list)
    for e in objects:
        if e["collection"] != "Reserves" and e["kind"] != "cutout":
            boxes[e["owner"]].append(e)
    components = []
    for owner, parts in sorted(boxes.items()):
        if owner.startswith("splice:") or owner not in schedule.instances:
            continue
        body = [e for e in parts if e["kind"] in (("body", "flange") if owner == "box" else ("body", "board"))] or parts
        part = inputs.parts[value(schedule.instances[owner].part_id)]; pose = layout.placement.poses.get(owner)
        lo = [min(e["world_min_mm"][i] for e in body) for i in range(3)]; hi = [max(e["world_max_mm"][i] for e in body) for i in range(3)]
        components.append({"id": owner, "name": NAMES.get(owner, schedule.instances[owner].role.replace("_", " ")), "part_id": part.id, "maker": value(part.mfr), "model": value(part.mpn),
                           "mount": pose.mount_id if pose else "fixed", "turn_deg": pose.turn * 90 if pose else 0, "origin_mm": r3(g.transform(placed.frames[owner], (0., 0., 0.))),
                           "body_min_mm": lo, "body_max_mm": hi, "body_size_mm": r3([b - a for a, b in zip(lo, hi)]),
                           "dimension_basis": sorted({b for e in body for b in e["dimension_basis"]}), "object_ids": [e["id"] for e in parts]})

    cutouts = []
    for e in objects:
        if e["kind"] == "cutout" and e["id"].endswith("-flat"):
            continue
        if e["kind"] == "cutout":
            trim = next((x for x in objects if x["id"] == e["id"] + "-flat"), None)
            c = [(a + b) / 2 for a, b in zip(e["world_min_mm"], e["world_max_mm"])]; axis = 0 if abs(c[0]) > 180 else 1
            p = e["primitive"]
            cutouts.append({"id": e["id"], "for": e["owner"], "wall": ("X" if axis == 0 else "Y") + ("_POS" if c[axis] > 0 else "_NEG"), "centre_mm": r3(c), "shape": p["type"],
                            "diameter_mm": round(2 * p["radius_mm"], 2) if p["type"] == "cylinder" else None,
                            "size_mm": None if p["type"] == "cylinder" else r3([b - a for a, b in zip(e["world_min_mm"], e["world_max_mm"])]), "dimension_basis": e["dimension_basis"],
                            "note": "" if trim is None else f"round hole with one flat side: only the part inside x {trim['world_min_mm'][0]} to {trim['world_max_mm'][0]} mm is cut away"})
    screws, seen = [], set()
    for e in objects:
        tag = e["id"].split(":", 1)[1]; hit = re.match(r"(plate-hole-\d+|hole-\d+|ear-\d+|standoff-\d+|mount[a-z]*-\d+|rail-[a-z]*-?\d+)", tag)
        if hit and (e["owner"], hit[1]) not in seen and layout_mount(layout, e["owner"]) in ("plate", "fixed"):
            seen.add((e["owner"], hit[1])); c = [(a + b) / 2 for a, b in zip(e["world_min_mm"], e["world_max_mm"])]
            screws.append({"component": e["owner"], "hole": hit[1], "x_mm": round(c[0], 2), "y_mm": round(c[1], 2), "read_from": e["id"], "dimension_basis": e["dimension_basis"]})

    head = {"layout_sha256": digest, "units": "mm", "axes": "right-handed; X along the 400 mm side, Y along the 300 mm side, Z from the floor to the lid",
            "origin": "centre of the inner floor surface of the box (Z = 0 is the inside of the floor)", "worn_up": layout.placement.up_side,
            "worn_up_means": f"the {layout.placement.up_side} wall points up when the backpack is worn; the lid (+Z) points away from the wearer",
            "matrix": "matrix_world_mm is row-major 4x4; world point = matrix * local point"}
    motion = inputs.enclosure.lid_motion
    lid = {"hinge_origin_mm": list(value(motion.origin_mm)), "hinge_axis": list(value(motion.axis)), "opening_rad": value(motion.sweep_rad), "basis": "estimate"}
    dump = lambda name, body: (out / name).write_text(json.dumps(body, indent=1, sort_keys=False), encoding="utf-8")
    dump("geometry.json", {"schema": "heron-box-geometry/1", **head, "data_payload_sha256": payload, "lid_motion": lid, "components": components, "cutouts": cutouts, "plate_screws": screws, "objects": objects})
    dump("wires.json", {"schema": "heron-box-wires/1", **head, "proven_together": sorted(proven), "unresolved": sorted(w["id"] for w in wires if w["status"] != "proven together"),
                        "arc_rule": "point(t) = centre + radius * (radial0 * cos(sweep*t) + tangent0 * sin(sweep*t)), t from 0 to 1", "wires": wires})
    table(out / "components.csv", ["id", "name", "maker", "model", "mount", "turn_deg", "origin_x_mm", "origin_y_mm", "origin_z_mm", "body_dx_mm", "body_dy_mm", "body_dz_mm", "body_min_xyz_mm", "body_max_xyz_mm", "dimension_basis"],
          [[c["id"], c["name"], c["maker"], c["model"], c["mount"], c["turn_deg"], *c["origin_mm"], *c["body_size_mm"], " / ".join(map(str, c["body_min_mm"])), " / ".join(map(str, c["body_max_mm"])), ", ".join(c["dimension_basis"])] for c in components])
    table(out / "cutouts.csv", ["id", "for", "wall", "x_mm", "y_mm", "z_mm", "shape", "diameter_mm", "size_xyz_mm", "dimension_basis", "note"],
          [[c["id"], NAMES.get(c["for"], c["for"]), c["wall"], *c["centre_mm"], c["shape"], c["diameter_mm"], "" if c["size_mm"] is None else " x ".join(map(str, c["size_mm"])), ", ".join(c["dimension_basis"]), c["note"]] for c in cutouts])
    table(out / "plate_holes.csv", ["component", "hole", "x_mm", "y_mm", "read_from_object", "dimension_basis"], [[s["component"], s["hole"], s["x_mm"], s["y_mm"], s["read_from"], ", ".join(s["dimension_basis"])] for s in screws])
    table(out / "wires.csv", ["wire", "role", "colour", "awg", "from", "from_terminal", "to", "to_terminal", "route_length_mm", "splices", "status", "conflicts"],
          [[w["id"], w["role"], w["colour"], "/".join(map(str, dict.fromkeys(s["awg"] for s in w["spans"]))), w["from"]["component"], w["from"]["terminal"], w["to"]["component"], w["to"]["terminal"], w["length_mm"], len(w["splices"]), w["status"],
            "; ".join(sorted({c["with"] for c in w["conflicts"]}))] for w in wires])
    pins, bom = pinouts(out, inputs, layout, wires), bill(out, inputs, wires, layout)
    glb(out / "heron_box.glb", nodes, digest); print(len(pins), "pins", len(bom), "bill rows")
    print(len(objects), "objects", Counter(e["collection"] for e in objects)); print(len(wires), "wires", Counter(w["status"] for w in wires)); print(len(components), "components", len(cutouts), "cutouts", len(screws), "plate holes")


CIRCUIT = {  # what a pin carries, in plain words, taken from the wire that ends on it
    "branch-body": "+24 V body (fused)", "branch-neck-head": "+24 V neck and head (fused)", "branch-leg-l": "+24 V left leg (fused)", "branch-leg-r": "+24 V right leg (fused)",
    "mast-return": "ground, mast", "leg-return": "ground, legs", "mast-body-data": "data line, body", "mast-neck-data": "data line, neck", "mast-head-data": "data line, head", "leg-data": "data line, legs",
    "mast-spk-plus": "speaker +", "mast-spk-minus": "speaker -", "strap-d6": "strap button, Nano D6", "strap-d7": "strap button, Nano D7", "strap-d10": "strap button, Nano D10", "strap-d11": "strap button, Nano D11", "strap-common": "strap buttons, common ground"}


def pinouts(out, inputs, layout, wires):
    rows, schedule = [], inputs.schedule
    ends = defaultdict(list)
    for w in wires:
        for mine, far in ((w["from"], w["to"]), (w["to"], w["from"])):
            ends[mine["component"], mine["terminal"]].append((w, far))
    for name in ("dt8p", "dt6p"):
        for cavity in range(1, int(name[2]) + 1):
            used = ends.get((name, f"c{cavity}"), [])
            for w, far in used or [(None, None)]:
                rows.append((name.upper(), cavity, "sealing plug, no contact" if w is None else CIRCUIT.get(w["id"], w["id"]), "" if w is None else w["id"], "" if w is None else w["colour"],
                             "" if w is None else "/".join(map(str, dict.fromkeys(s["awg"] for s in w["spans"]))), "" if w is None else f"{far['component']}:{far['terminal']}"))
    for name in ("strap-buttons", "pcb", "nano", "wg", "five", "nine", "lvd", "switch", "main-holder", "five-inline-fuse", "branch-block", "hv", "gnd", "fan", "battery-receiver", "usb", "sense-resistor"):
        for (owner, terminal), used in sorted(ends.items()):
            if owner == name:
                for w, far in used:
                    rows.append((name, terminal, CIRCUIT.get(w["id"], w["role"].replace("_", " ")), w["id"], w["colour"], "/".join(map(str, dict.fromkeys(s["awg"] for s in w["spans"]))), f"{far['component']}:{far['terminal']}"))
    table(out / "pinouts.csv", ["connector_or_part", "pin_or_terminal", "carries", "wire", "colour", "awg", "other_end"], rows)
    return rows


def bill(out, inputs, wires, layout):
    """Counts from the schedule and this layout. It is a list of what the model contains, not an order list."""
    rows, schedule = [], inputs.schedule; count = Counter(value(d.part_id) for d in schedule.instances.values())
    for part_id, n in sorted(count.items()):
        part = inputs.parts[part_id]; users = sorted(k for k, d in schedule.instances.items() if value(d.part_id) == part_id)
        rows.append(("part", part_id, value(part.mfr) or "unknown", value(part.mpn) or "unknown, not chosen", n, "piece", ", ".join(users) if len(users) < 5 else f"{users[0]} .. {users[-1]}", BASIS.get(part.mpn.status, part.mpn.status)))
    rows.append(("part", "sealed-crimp-class", "unknown", "sealed crimp splice, product not chosen", len(layout.splices), "piece", ", ".join(sorted(k.split(":")[1] for k in layout.splices)), "estimate"))
    rings = Counter()
    for w in wires:
        for end in (w["from"], w["to"]):
            if "ring" in end["exit"]:
                rings[end["exit"].split("-ring-", 1)[1].replace("-ring-", "+")] += 1
    for size, n in sorted(rings.items()):
        rows.append(("terminal", "ring " + size, "unknown", "product not chosen", n, "piece", "bar screws", "estimate"))
    for (awg, colour), length in sorted({k: math.fsum(s["length_mm"] for w in wires for s in w["spans"] if (s["awg"], w["colour"]) == k) for k in {(s["awg"], w["colour"]) for w in wires for s in w["spans"]}}.items(), key=str):
        rows.append(("wire", f"{awg} AWG {colour}" if colour else "USB cable", "", "stranded silicone" if colour else "", round(length / 1000, 2), "m on the model", "add 60 mm per wire and reserve", "derived"))
    table(out / "bom.csv", ["group", "id", "maker", "model", "quantity", "unit", "used_for", "basis"], rows)
    return rows


def layout_mount(layout, owner):
    pose = layout.placement.poses.get(owner)
    return pose.mount_id if pose else "fixed"


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2], Path(sys.argv[3]))
