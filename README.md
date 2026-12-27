# Great Blue Heron electronics box: layout package

**Provisional design. Not for drilling, buying, building, powering or wearing.**
All 43 wires are proven, in the model, to run together without touching each other or any part.
Nothing in this package was measured on real parts, and the user has not approved it for building.
Layout `55cb499abbb3d019a86582811d7f8b9f5507e0981351f60e4ba7533170bdd105`

## What is where

| Path | Content |
| --- | --- |
| `blender/build_heron_box.py` | Builds the model in Blender from the files in `design/`: real solids, real wall openings, wires as curves, lid on a hinge |
| `blender/heron_box.glb` | The same model as finished meshes, for a quick look or for other programs |
| `design/geometry.json` | Every solid with position, size, tolerance and the origin of its dimensions; parts, wall openings, plate holes, lid hinge |
| `design/wires.json` | Every wire: ends, colour, gauge, exact lines and arcs, a ready-made point list, status and conflicts |
| `design/*.csv` | Parts, wires, pin assignments, wall openings, plate holes, bill of materials |
| `drawings/` | The dimensioned layout sheet and three plain drawings: placement, plate holes, wall openings |
| `previews/` | Pictures of the model made without Blender, to compare with your import |
| `docs/design-report.md` | The design in words and tables, what was checked, what is open |
| `docs/checks.md` | How each check works, what it skips, failed runs, whose approval this is |
| `docs/measurement-checklist.md` | What to measure on the real parts |
| `docs/decisions.md` | The decisions and assumptions behind the layout, condensed |
| `validation/` | Full output of the checking programs |
| `source/` | The layout program, its input data, the native layout file and the scripts that made this package |
| `MANIFEST.json`, `SHA256SUMS` | Every file with purpose, size and checksum |

## Units, axes, origin

- All files: **millimetres**. The Blender scene and the GLB: metres (1 mm = 0.001), shown as mm in Blender.
- Right-handed. **X** along the 400 mm side, **Y** along the 300 mm side from the latches to the hinges, **Z** from the floor to the lid.
- Origin: the centre of the **inner** floor surface. Z = 0 is the inside of the floor, the floor itself lies below.
- Walls: `X_NEG`, `X_POS`, `Y_NEG` (latches), `Y_POS` (hinges). Worn on the back, **Y_NEG points up** and the lid points away from the wearer.
- `matrix_world_mm` is a 4x4 matrix, row by row; world point = matrix x local point.

## Object names

`part:volume`, for example `wg:body` (body of the 24 V converter) or `box:Y_NEG-shell`. Wires: `wire:<wire>:<section>`, crimps: `splice:<wire>:body`.
In Blender each object also carries the custom properties `heron_id`, `owner`, `part_id`, `kind` and `dimension_basis`; wires carry `status`, `from`, `to`, `awg` and `conflicts`.

Collections: Enclosure base, Enclosure lid, Mounting plate, Components, Wall fittings, DT connectors, Splices, Wires proven, Wires unresolved, Cutouts, Reserves.

## Build the model in Blender

You need Blender 3.6 or newer. No add-on, no Python package, no internet.

1. Unpack the zip anywhere and open a command line in the unpacked folder.
2. Run this as one line:

```
blender --background --factory-startup --python-expr "import bpy; bpy.ops.wm.read_factory_settings(use_empty=True)" --python blender/build_heron_box.py -- --save heron_box.blend
```

3. The script must print `size check: all match`. Then open `heron_box.blend`.

Or by hand: new empty file, *Scripting* tab, open `blender/build_heron_box.py`, *Run Script*.

| Option after `--` | Effect |
| --- | --- |
| `--open-lid 90` | Opens the lid by this many degrees (or turn the empty `LID_PIVOT` later) |
| `--reserves` | Also builds the space kept free for tools, plugs and cables, as a hidden collection |
| `--no-holes` | Leaves the walls solid |
| `--design FOLDER` | Reads the files from another folder |
| `--save FILE` | Saves a .blend file. Refuses to replace an existing file unless you add `--overwrite` |

**Running it again never deletes or changes anything in the file.** Each run adds a new collection: `Heron box`, `Heron box.001` and so on. Delete an older one yourself. In a scene that already has objects the script also leaves the unit settings alone.

Without the script: *File > Import > glTF 2.0*, choose `blender/heron_box.glb`. There the wall openings are black discs, not holes.

**Tested how:** no Blender was available on the machine that made this package. The script ran against a stand-in for Blender's Python interface, which checked all 440 solids, all wires, the position of the openings and the repeated run. The GLB was read back by a separate program and compared with `geometry.json`. The first run in a real Blender is still to be done; the boolean openings have never been seen there.

## Notes for readers

- Sources of single values are named in `source/data/sources.json`. Locators beginning with `agent://`, `requirements/` or `source/docs/` point to working notes that are not part of this package; the note beside them says what was found. The two rule books named there with the folder "design" are in `source/spec/` here.
- The tests of the program and the stand-in for Blender are not part of the package. A module named `bpy` next to the script would keep the real one from loading.
- Product names belong to their makers. No maker has checked or endorsed this layout.

## Make the files again (optional)

You do not need this for the Blender model. From the folder `source/`, with Python (made and tested with 3.13.14 only), numpy and scipy (versions in `source/pyproject.toml`), and pymupdf for the drawing sheet, PDF and PNG. The published files were made on Windows with numpy 2.3.4, scipy 1.16.2 and PyMuPDF 1.28.2; other versions may give slightly different last digits and a different build entry:

```
python -B scripts/check_layout.py design/layout.json out
python -B scripts/run_refuter.py design/layout.json out/refuter.json
python -B scripts/export_package.py design/layout.json design/joint.json out/design
python -B scripts/make_drawings.py out/design out/drawings
```

The layout search itself also needs Node.js 24. It is not needed for the model. `source/research/` holds the experimental programs that found and repaired the routes, with their own README; use them to shorten and tidy the routes, or to search for further layouts.
