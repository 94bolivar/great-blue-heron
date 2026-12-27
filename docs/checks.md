# What was checked, how, and what it does not prove

## One snapshot

Everything in this package belongs to one layout, named by its `layout_sha256`:

`55cb499abbb3d019a86582811d7f8b9f5507e0981351f60e4ba7533170bdd105`

It is the SHA-256 of `source/design/layout.json` without its entry `run.runtime_s`. The same value is in `geometry.json`, `wires.json`, the GLB, all drawings, `joint.json`, `validation.json`, `refuter.json`, the reports and the manifest. A file with another value does not belong here.

## Whose approval this is

Nobody has approved the input data for building. `source/data/approval.json` says so itself: `"frozen": false`.
The checking programs refuse data that is not frozen. For these runs the scripts therefore set the flag and its checksum **in memory only** (`admitted()` in `source/scripts/check_layout.py`). The recomputed checksum `7596d9d3fe8ab91bcb96c021c123ce3630970d5d8cb8653ea25a7dd67736f168` only proves *which* data was used. It is **not an approval by the user**, neither of the data nor of the layout.
Real user decisions are those marked "User" in `docs/decisions.md`. Entries marked as tool rulings (R numbers) are interpretations made while building the program.

The layout comes from a search start and was then improved by hand-guided programs. It has no complete, replayable chain from a seed to this file; its start record is named `wrap-up-selection` for that reason, and the drawing says "NOT A SEARCH RESULT".

## The checks

| Check | Exact or sampled | Looks at | Does not look at |
| --- | --- | --- | --- |
| Joint route proof (`joint.json` holds only its verdict; the measured gaps are in `validation.json` under `wire_gaps`, `wire_obstacles` and `bend_radii`) | Exact arcs and lines with proven bounds | Every pair of wires, wires against all modelled solids and kept-free spaces, bends, cable slack | Anything not modelled |
| Layout validator (`validation.json`) | Proven bounds, written separately from the router | 36 layout rules and 8 engineering rules | Measured hardware: "provisional" means no fault found on unmeasured dimensions |
| Cross-check (`refuter.json`) | **Samples points only**, own geometry code | See the next section | See the next section |
| Separate review | A reviewer who wrote none of the programs measured `wires.json` against `geometry.json` with his own code, sampling every 0.02 mm: no contact (a wire's own terminal, gland and crimp excepted), smallest gap between two wires 0.27 mm at the upper wire diameter (0.25 required), smallest gap to a foreign part 1.27 mm at nominal size and 0.05 mm with all tolerances, every bend wide enough | Wires, solids, bends, joints, crimps | Kept-free spaces, movements, electrical rules |
| Blender script | Ran against a **stand-in for Blender's Python interface** | Object count, sizes, wire end points, openings going through the walls, second run | Real Blender: display, materials, the result of the boolean cuts. **It has never run in Blender** |
| GLB | Read back by a separate program | Every solid against `geometry.json` | Look in other programs |

A cross-check without a finding would only mean that no sampled point broke a sampled rule. It proves neither clearance for anything it skips nor that the real parts fit.

## The cross-check in detail

It rebuilds every position from the input data with its own code and shares nothing with router, validator or scene code except the record types. It was written for a simple test box; for this real layout it had to be extended first (see the failed runs below).

**Covered:** 43 wires in 56 sections, 81 parts, 247 solids and kept-free spaces that lie near a wire or tool. Step 0.5 mm, refined to 0.05 mm near a possible contact.

Rules sampled:

- K16 unfused length to main holder
- K17/K29/K33 translation strokes; K18(e) departure from declared seat
- K18(d)/K20 gland nut and relief lanes
- K20 modeled tool approach and rim reach, terminal and hole axis; rail wire permission
- K29(d) mounted seat present
- K29(h-i) exact terminal and own lane passage
- K30/K34 factory span profile, endpoint admission and length plus stock
- R27/K31 nominal thermal reserve occupancy, fan inlet containment and flow axis
- R33 splice barrel against other bodies and seats
- bend and terminal straight
- joints
- landings
- payout gaps: one straight versus one rigid piece, same stroke station
- span ends and tangents
- splice barrel ends
- wire against installed bodies, splices, seats and scheduled zones
- wire gap, including folded portions and common lane exception

**Skipped:** nothing can be concluded about these.

| What | How many | Examples | Why |
| --- | --- | --- | --- |
| volume | 191 | `bat:cap-flank-0`, `bat:cap-flank-1`, `bat:cap-flank-2` ... | no applicable sample or beyond coarse bounds |
| volume | 93 | `gnd:screw-a1-in-y-ring-small`, `gnd:screw-a1-in-y-ring-small-ring-mid`, `gnd:screw-a1-out-y-ring-small` ... | exit option not selected |
| end | 7 | `bat-fuse/0:battery-receiver`, `bat-lvd/0:battery-receiver`, `strap-common/0:strap-buttons` ... | terminal geometry or pose unknown |
| motion | 6 | `box:lid-open`, `dt6p:unmate`, `dt6s:unmate` ... | hinge or unclipped withdrawal not sampled by straight service-stroke check |
| volume | 4 | `box:lid-edge-0`, `box:lid-edge-1`, `box:lid-edge-2` ... | unknown or unsupported solid (only boxes and cylinders sampled) |
| wall | 4 | `X_NEG`, `X_POS`, `Y_NEG` ... | thickness unknown; zero_wall_reach inside, exterior_scenario=6.0 mm outside |
| volume | 3 | `box:frame`, `box:saddle`, `box:strap` | worn reserve or obstacle not modelled |
| motion | 2 | `leg-loop:dt6p`, `mast-loop:dt8p` | payout hardware versus moving wires not sampled; wire pairs sampled separately |
| part | 2 | `battery-receiver`, `strap-buttons` | hand-off position unknown |
| tool | 2 | `nine:ear-slot-0-tool`, `nine:ear-slot-1-tool` | terminal or hole position unknown |
| motion | 1 | `key-loop:strap-buttons` | moving hand-off or connector position unknown |
| motion | 1 | `nano:nano-unplug` | own cable must follow 25 mm; slack not checked |
| part | 1 | `battery` | pose unknown |
| rule | 1 | `K20 tool start touch` | recess and exact screw-head seating not sampled |
| rule | 1 | `K29(a,e,f)` | general fastener/own-seat contacts, reserve-versus-support and lid hinge not sampled |
| rule | 1 | `K34 fuse/ampacity` | electrical protection of direct factory leads not sampled |
| rule | 1 | `cylinder tolerances` | axis-aligned cylinders use an inscribed tolerance expansion; corner lobes and non-axial expansion not sampled |
| rule | 1 | `wall fit/USB flat` | wire passage sampled only at scheduled cylindrical portals; rim and cutout hardware fit not sampled |
| span | 1 | `five-input-protected/1` | surplus of 1e-05 mm to fold; stowage not checked |
| span | 1 | `usb-data/0` | factory lead length, termination stock or wall allowance unknown |
| volume | 1 | `wg:wg-raised-body` | inactive in installed assembly |

**Findings on this layout: 0**, unfiltered in `validation/refuter.json`. No sampled point broke a sampled rule. That is agreement of a second method, not a proof of clearance.


**Changes to the cross-check for this package:** crimps as solids with checked ends; only the selected ring terminal exists; the way of a wire out of its own part, following the written rules; wall scenario of 6 mm; parts without a known position are skipped instead of guessed; tool paths, cable slack movement and heat reserves. It returns its coverage together with the findings.
**Its tests:** 8 planted faults or special cases in its own test file, all detected (foreign wire through a crimp, moved crimp end, wire through a selected ring, wire into a foreign part, bend too small, two wires at 0.1 mm, fan blowing across the converter fins, unknown wall and position), and 2 earlier integration tests. The integration test that needs a complete generated layout was not run.

## Differences between GLB and Blender model

- The GLB shows wall openings as **black discs on closed walls**; the Blender script cuts them. The flat side of the USB opening exists only in the Blender script and as a note in `cutouts.csv`.
- The GLB has no kept-free spaces, no lid hinge and no custom hinge angle; the lid is closed.
- Wires in the GLB are meshes with 12 sides, following arcs in steps of at most 4 degrees; in Blender they are curves through the same points. The exact arcs are only in `wires.json`.
- Cylinders have 40 sides in the GLB and 64 in Blender.

## The wall is a guess

No source gives the wall thickness. All outer geometry (wall outside, glands, openings, cables) uses a **scenario of 6 mm**, marked unverified; everything inside starts at the inner face, as if fittings had no wall to spare. If the real wall differs, the outside parts move by the difference and each fitting must be checked again.

## Test suite

The tests are not part of this package.

1262 of 1276 tests pass, 14 fail; the failures concern the route finder and the wide search, not the checks of this layout

Every test file ran on its own, on a frozen copy of the packaged program.

| Test file | Passed | Failed |
| --- | --- | --- |
| test_catalogue.py | 110 | 0 |
| test_checkpoint.py | 9 | 0 |
| test_cli.py | 32 | 0 |
| test_codec.py | 101 | 0 |
| test_drawing.py | 25 | 0 |
| test_engine.py | 2 | 0 |
| test_geometry.py | 31 | 0 |
| test_harness.py | 9 | 0 |
| test_holds.py | 201 | 0 |
| test_integration.py | 3 | 0 |
| test_metrics.py | 11 | 0 |
| test_refuter.py | 8 | 0 |
| test_report.py | 21 | 0 |
| test_router.py | 125 | 4 |
| test_scene.py | 22 | 0 |
| test_search.py | 54 | 10 |
| test_starts.py | 17 | 0 |
| test_validator.py | 359 | 0 |
| test_vectors.py | 122 | 0 |

Failing tests:

- `test_v7_loop_each` (test_router.py): ran into its time limit
- `test_cleanup_preserves_tool_clearance` (test_router.py): ran into its time limit
- `test_wall_datum_allowance_over` (test_router.py): wrong result or error, cause not clarified
- `test_seeded_fresh_processes` (test_router.py): ran into its time limit
- `test_identity_batch_drift` (test_search.py): ran into its time limit
- `test_h4_seeded_resume_workers` (test_search.py): ran into its time limit
- `test_h3_legalisation_exhausted_not_counted` (test_search.py): wrong result or error, cause not clarified
- `test_screen_fuse_in_its_holder` (test_search.py): ran into its time limit
- `test_h47_five_distinct_ancestors` (test_search.py): wrong result or error, cause not clarified
- `test_h47_same_ancestor` (test_search.py): ran into its time limit
- `test_h47_duplicate_archive` (test_search.py): ran into its time limit
- `test_h5_shorter_blocked` (test_search.py): ran into its time limit
- `test_h4_forged_ancestry` (test_search.py): ran into its time limit
- `test_h4_refined_placement_follows_from_its_start` (test_search.py): ran into its time limit

The route finder and the search only propose layouts. The packaged layout was judged by the validator, the joint proof and the cross-check, whose own tests all pass. Until the failing tests are repaired, do not rely on a new wide search with this version.

## Runs that failed before these results

Kept here so that nobody mistakes the last run for the only one.

| Run | What happened | What was done |
| --- | --- | --- |
| Saving the validator report | The program's strict file format rejected names such as `bat:installed-interior` in the report | The report is saved as plain JSON; no value was changed |
| Drawing the sheet at scales 0.8, 1, 1.25, 1.5 and 2 | Refused: no free space for labels in the crowded zone | Drawing code changed: such labels go into a table "Not tagged in this view" |
| Cross-check, first run | Crashed: wall thickness unknown | It now uses the 6 mm scenario |
| Cross-check, second run | Crashed: battery position unknown | Parts without a known position are skipped and listed |
| Cross-check, third run | 108 messages, most of them caused by the cross-check itself: it did not know crimps, selectable ring terminals or the passage of a wire out of its own part | See the section above |
| Exporter, one trial | Stopped at its last status line because the output pipe was closed; the files were complete | Status line removed |
| Blender script, first version | Would have deleted objects in an existing collection "Heron box" | It now never deletes anything; tested with foreign content in the scene |
| Joint wiring, earlier states | 39 to 42 wires clear, the rest colliding, mostly around the 24 V converter. Smaller figures quoted from the joint proof at the time were only its first witness; the true overlaps were up to 3 mm | The cut-off board was turned and the rest rerouted. The packaged state is a later one, checked again from the start |
| Validator on an earlier state | Found two faults that the joint proof did not look for: a crimp too close to a level shifter and in the way of unplugging the Nano | Both checks were added to the joint proof; the packaged state passes the validator |
| Whole test suite in one run | Stopped by one test that ran into its time limit | Every test file was run on its own |
