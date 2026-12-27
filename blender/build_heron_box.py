"""Builds the Great Blue Heron electronics box in Blender from geometry.json and wires.json.

  blender --background --factory-startup --python-expr "import bpy; bpy.ops.wm.read_factory_settings(use_empty=True)" ^
          --python blender/build_heron_box.py -- --save heron_box.blend        (one line; ^ is the Windows line break)
  or open this file in Blender's Text Editor and press Run Script.

Options after "--":
  --design FOLDER    folder with geometry.json and wires.json (default: ../design next to this script)
  --save FILE        write a .blend file at the end; refuses an existing file
  --overwrite        allow --save to replace an existing file
  --reserves         also build the invisible keep-out volumes (tool, plug and cable space), hidden from view
  --no-holes         leave the walls solid instead of cutting the openings
  --open-lid DEGREES turn the lid open by this angle (0 closed, 90 open)
Running it again never deletes or changes anything that is already in the file: each run adds a new collection
("Heron box", then "Heron box.001", ...). Delete an older one yourself if you no longer want it. Objects of a later run
get a number added to their name as well; the custom property heron_id always holds the original ID.
Needs Blender 3.6 or newer and nothing else. Lengths in the files are mm; the scene is in metres, shown as mm.
"""
import argparse, json, math, sys
from pathlib import Path

import bpy
from mathutils import Matrix, Vector

MM = 0.001
OVERCUT_MM = 2.0
ROOT = "Heron box"
ORDER = ["Enclosure base", "Enclosure lid", "Mounting plate", "Components", "Wall fittings", "DT connectors",
         "Splices", "Wires proven", "Wires unresolved", "Cutouts", "Reserves"]
LOOK = {  # colour RGBA, metallic, roughness
    "Enclosure base": ((.55, .57, .60, .35), 0, .5), "Enclosure lid": ((.55, .57, .60, .20), 0, .5), "Mounting plate": ((.75, .76, .78, 1), .9, .35),
    "Wall fittings": ((.03, .03, .035, 1), 0, .6), "DT connectors": ((.10, .11, .12, 1), 0, .6), "Splices": ((.80, .25, .10, 1), 0, .5),
    "Reserves": ((1, .6, .1, .12), 0, .8), "Cutouts": ((0, 0, 0, 1), 0, .9),
    "body": ((.10, .20, .32, 1), 0, .55), "board": ((.02, .22, .07, 1), 0, .6), "fastener": ((.70, .70, .72, 1), 1, .3), "lug": ((.80, .58, .15, 1), 1, .35),
    "flange": ((.30, .32, .35, 1), .5, .45)}
WIRE = {"red": (.70, .03, .02, 1), "black": (.012, .012, .014, 1), "blue": (.02, .12, .70, 1), "yellow": (.85, .60, .02, 1), "violet": (.32, .05, .55, 1),
        "orange": (.90, .28, .02, 1), "grey": (.40, .40, .42, 1), None: (.05, .05, .05, 1)}


# Running by hand and the script cannot find the files? Write the folder "design" here, for example r"D:\package\design".
DESIGN_FOLDER = ""


def stop(message):
    """End with an error. SystemExit would close Blender together with unsaved work when run from the Text Editor."""
    raise SystemExit(message) if bpy.app.background else RuntimeError(message)


def design_folder():
    """The folder "design" beside the folder of this script, however the script was started."""
    if DESIGN_FOLDER:
        return Path(DESIGN_FOLDER)
    starts = [Path(__file__)] if "__file__" in globals() else []
    starts += [Path(bpy.path.abspath(t.filepath)) for t in bpy.data.texts if t.filepath]
    if bpy.data.filepath:
        starts.append(Path(bpy.data.filepath))
    for start in starts:
        for up in list(start.parents)[:3]:
            if (up / "design" / "geometry.json").is_file():
                return up / "design"
    return Path.cwd() / "design"


def arguments():
    p = argparse.ArgumentParser(prog="build_heron_box")
    p.add_argument("--design", type=Path); p.add_argument("--save", type=Path); p.add_argument("--overwrite", action="store_true"); p.add_argument("--reserves", action="store_true")
    p.add_argument("--no-holes", action="store_true"); p.add_argument("--open-lid", type=float, default=0.)
    given = p.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
    if given.design is None:
        given.design = design_folder()
    if not (given.design / "geometry.json").is_file():
        stop(f"geometry.json not found in {given.design}; pass --design FOLDER or fill in DESIGN_FOLDER")
    return given


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return tuple(x / n for x in v)


def primitive_mesh(p, over=0., segments=64):
    """Vertices in mm and faces of one primitive; over lengthens an opening along its axis (local Z) at both ends."""
    if p["type"] == "box":
        a, b = [*p["min_mm"][:2], p["min_mm"][2] - over], [*p["max_mm"][:2], p["max_mm"][2] + over]
        v = [(x, y, z) for z in (a[2], b[2]) for y in (a[1], b[1]) for x in (a[0], b[0])]
        return v, [(0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)]
    if p["type"] == "cylinder":
        axis = unit(tuple(q - o for o, q in zip(p["start_mm"], p["end_mm"])))
        a = tuple(x - over * t for x, t in zip(p["start_mm"], axis)); b = tuple(x + over * t for x, t in zip(p["end_mm"], axis))
        u = unit(cross(axis, (1., 0., 0.) if abs(axis[0]) < .8 else (0., 1., 0.))); w = cross(axis, u); n = segments
        v = [tuple(c[i] + p["radius_mm"] * (math.cos(2 * math.pi * k / n) * u[i] + math.sin(2 * math.pi * k / n) * w[i]) for i in range(3)) for c in (a, b) for k in range(n)]
        return v, [tuple(range(n - 1, -1, -1)), tuple(range(n, 2 * n)), *((k, (k + 1) % n, n + (k + 1) % n, n + k) for k in range(n))]
    return [tuple(x) for x in p["vertices_mm"]], [tuple(f) for f in p["faces"]]


def material(name, colour, metallic=0., roughness=.55):
    found = bpy.data.materials.get(name)
    if found:
        return found
    made = bpy.data.materials.new(name); made.use_nodes = True; made.diffuse_color = colour
    made.metallic, made.roughness = metallic, roughness
    for node in made.node_tree.nodes:
        if node.type == "BSDF_PRINCIPLED":
            node.inputs["Base Color"].default_value = colour; node.inputs["Metallic"].default_value = metallic
            node.inputs["Roughness"].default_value = roughness; node.inputs["Alpha"].default_value = colour[3]
    if colour[3] < 1 and hasattr(made, "blend_method"):
        made.blend_method = "BLEND"
    return made


def collections():
    """Always a new set. Blender itself makes the names unique (Heron box.001), nothing that exists is touched."""
    root = bpy.data.collections.new(ROOT); bpy.context.scene.collection.children.link(root); made = {}
    for name in ORDER:
        made[name] = bpy.data.collections.new(name); root.children.link(made[name])
    return root, made


def solid(entry, where, over=0.):
    vertices, faces = primitive_mesh(entry["primitive"], over)
    data = bpy.data.meshes.new(entry["id"]); data.from_pydata([tuple(x * MM for x in v) for v in vertices], [], faces)
    data.validate(); data.update()
    if entry["primitive"]["type"] == "cylinder":
        for face in data.polygons:
            face.use_smooth = len(face.vertices) == 4
    item = bpy.data.objects.new(entry["id"], data); m = [row[:] for row in entry["matrix_world_mm"]]
    for row in m[:3]:
        row[3] *= MM
    item.matrix_world = Matrix(m); where.objects.link(item)
    key = entry["collection"] if entry["collection"] in LOOK else entry["kind"] if entry["kind"] in LOOK else "body"
    data.materials.append(material("heron " + key, *LOOK[key]))
    for name in ("owner", "part_id", "kind"):
        item[name] = entry[name]
    item["heron_id"] = entry["id"]; item["dimension_basis"] = ", ".join(entry["dimension_basis"])
    return item


def wire(entry, span, where):
    data = bpy.data.curves.new(span["id"], "CURVE"); data.dimensions = "3D"; data.bevel_depth = span["outer_diameter_mm"] / 2 * MM
    data.bevel_resolution = 4; data.use_fill_caps = True
    line = data.splines.new("POLY"); points = span["centerline_mm"]; line.points.add(len(points) - 1)
    for target, p in zip(line.points, points):
        target.co = (p[0] * MM, p[1] * MM, p[2] * MM, 1.)
    line.use_smooth = True
    item = bpy.data.objects.new(span["id"], data); where.objects.link(item)
    data.materials.append(material(f"heron wire {entry['colour']}", WIRE.get(entry["colour"], WIRE[None])))
    for name, value in (("heron_id", span["id"]), ("wire", entry["id"]), ("status", entry["status"]), ("awg", span["awg"] or ""),
                        ("from", f"{entry['from']['component']}:{entry['from']['terminal']}"), ("to", f"{entry['to']['component']}:{entry['to']['terminal']}"),
                        ("conflicts", ", ".join(sorted({c["with"] for c in entry["conflicts"]})))):
        item[name] = value
    return item


def cut_openings(objects, built, where):
    """Real holes: one boolean per opening. An opening with a flat side is the circle cut down to the box named "...-flat"."""
    cutters = [e for e in objects if e["kind"] == "cutout"]; done = 0
    for e in cutters:
        if e["id"].endswith("-flat"):
            trim = built[e["id"]]; trim.display_type = "WIRE"; trim.hide_render = True
            step = built[e["id"].removesuffix("-flat")].modifiers.new("flat side", "BOOLEAN"); step.operation = "INTERSECT"; step.object = trim
            continue
        middle = [(a + b) / 2 for a, b in zip(e["world_min_mm"], e["world_max_mm"])]; axis = 0 if abs(middle[0]) > 180 else 1
        wall = built[f"box:{'XY'[axis]}_{'POS' if middle[axis] > 0 else 'NEG'}-shell"]
        cutter = built[e["id"]]; cutter.display_type = "WIRE"; cutter.hide_render = True
        step = wall.modifiers.new("opening " + e["id"], "BOOLEAN"); step.operation = "DIFFERENCE"; step.object = cutter; done += 1
    where.hide_viewport = True
    return done


def hinge(lid, motion, where):
    pivot = bpy.data.objects.new("LID_PIVOT", None); pivot.empty_display_size = .03
    pivot.location = Vector([x * MM for x in motion["hinge_origin_mm"]]); where.objects.link(pivot)
    bpy.context.view_layer.update()
    for item in lid:
        keep = item.matrix_world.copy(); item.parent = pivot; item.matrix_parent_inverse = pivot.matrix_world.inverted(); item.matrix_world = keep
    pivot.rotation_mode = "AXIS_ANGLE"; bpy.context.view_layer.update()
    return pivot


def check(objects, built):
    """World size of every object against the size in the file, 0.02 mm."""
    wrong = []
    for e in objects:
        item = built.get(e["id"])
        if item is None or e["kind"] == "cutout":
            continue
        corners = [item.matrix_world @ v.co for v in item.data.vertices]
        for i in range(3):
            lo, hi = min(c[i] for c in corners) / MM, max(c[i] for c in corners) / MM
            slack = .02 if e["primitive"]["type"] != "cylinder" else .02 + e["primitive"]["radius_mm"] * .006
            if abs(lo - e["world_min_mm"][i]) > slack or abs(hi - e["world_max_mm"][i]) > slack:
                wrong.append(e["id"]); break
    return wrong


def main():
    given = arguments()
    shape = json.loads((given.design / "geometry.json").read_text(encoding="utf-8")); wiring = json.loads((given.design / "wires.json").read_text(encoding="utf-8"))
    if given.save and given.save.exists() and not given.overwrite:
        stop(f"{given.save} exists; choose another name or add --overwrite")
    if not bpy.context.scene.objects:  # an empty scene is ours to set up, any other keeps its own units
        units = bpy.context.scene.unit_settings; units.system = "METRIC"; units.length_unit = "MILLIMETERS"; units.scale_length = 1.
    (root, where), built = collections(), {}
    for entry in shape["objects"]:
        if entry["collection"] == "Reserves" and not given.reserves:
            continue
        built[entry["id"]] = solid(entry, where[entry["collection"]], OVERCUT_MM if entry["kind"] == "cutout" else 0.)
    bpy.context.view_layer.update()
    strands = [wire(entry, span, where["Wires proven" if entry["status"] == "proven together" else "Wires unresolved"]) for entry in wiring["wires"] for span in entry["spans"]]
    holes = 0 if given.no_holes else cut_openings(shape["objects"], built, where["Cutouts"])
    where["Reserves"].hide_viewport = True; where["Reserves"].hide_render = True
    pivot = hinge([built[e["id"]] for e in shape["objects"] if e["moves_with_lid"] and e["id"] in built], shape["lid_motion"], where["Enclosure lid"])
    wrong = check(shape["objects"], built)  # closed lid, after parenting, so that a shifted lid shows up too
    pivot.rotation_axis_angle = (math.radians(given.open_lid), *shape["lid_motion"]["hinge_axis"])
    print(f"HERON BOX in collection {root.name!r}: {len(built)} solids, {len(strands)} wire sections of {len(wiring['wires'])} wires, {holes} openings; size check: {'all match' if not wrong else 'WRONG ' + ', '.join(wrong)}")
    print("PROVISIONAL LAYOUT, not for manufacture. Unresolved wires: " + (", ".join(wiring["unresolved"]) or "none"))
    if given.save:
        bpy.ops.wm.save_as_mainfile(filepath=str(given.save.resolve()))
    if wrong:
        stop("the size check failed: " + ", ".join(wrong))


if __name__ == "__main__":
    main()
