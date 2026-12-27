# Design report: electronics box, revision r1

**Status: provisional. Not for drilling, buying, building, powering or wearing.** Not approved by the user for any of these.
Layout `55cb499abbb3d019a86582811d7f8b9f5507e0981351f60e4ba7533170bdd105`; every file of the package carries this number.

## 1. Result in short

- All 43 wires are proven, in the model, to run together without touching each other or any part.
- The checking program ran 36 layout checks: **0 passed on verified data, 35 found no fault but rest on unmeasured dimensions, 1 failed**: ground wire as thick as its plus wire.
- Of 8 engineering checks, 7 cannot be answered without measurements or maker data, and 1 failed (section 9).
- The routes are clear in the model, but not tidy: 807 bends and visible detours (section 6).
- One layout was developed to this depth. The planned search with 1,000 full starts and the choice between five layouts **did not take place**; this is the best state found so far, not a proven optimum.

## 2. Enclosure

Zulkit B09BHVCNWP, outside 400 x 300 x 180 mm by the listing. Modelled inside: 364 x 263 mm up to 114 mm height, then narrowing into the lid; 165 mm to the closed lid. The mounting plate is modelled as 364 x 263 x 3.5 mm with its top at Z = 7 mm.
The listing and the drawings in it contradict each other, so the outside size is marked as conflicting and the wall thickness (6 mm in the model) as an estimate.

## 3. Placement

Position of the body in mm, seen in the axes of the README. "On" names the plate, a wall, a clip or the carrying part.

| Part | ID | X | Y | Z | Size | Turned | On | Dimensions from |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| DFPlayer Mini (sound) | `audio` | -60 to -40 | -112.5 to -92.5 | 18.6 to 37 | 20 x 20 x 18.4 | 90° | pcb:pad-grid | derived |
| PG16 gland, battery cable | `bat` | 124.5 to 155.6 | 121.5 to 167.5 | 24.4 to 55.5 | 31.1 x 46 x 31.1 | 0° | Y_POS-wall | derived |
| Fuse block, 4 branches (24 V) | `branch-block` | -75.7 to -31.9 | 24.9 to 117.4 | 7 to 39.5 | 43.8 x 92.5 x 32.5 | 90° | plate | maker data sheet |
| Pressure breather M12 | `breather` | -106 to -94 | -131.5 to -121.5 | 69 to 81 | 12 x 10 x 12 | 90° | Y_NEG-wall | derived |
| resistor | `data-r2` | 21.5 to 28.5 | -101.2 to -98.8 | 18.6 to 21.1 | 7 x 2.5 x 2.5 | 0° | pcb:pad-grid | derived |
| resistor | `data-r3` | -61 to -54 | -88.8 to -86.2 | 18.6 to 21.1 | 7 x 2.5 x 2.5 | 0° | pcb:pad-grid | derived |
| resistor | `data-r4` | -58.5 to -51.5 | -81.2 to -78.8 | 18.6 to 21.1 | 7 x 2.5 x 2.5 | 180° | pcb:pad-grid | derived |
| resistor | `data-r5` | 43.8 to 46.2 | -113.5 to -106.5 | 18.6 to 21.1 | 2.5 x 7 x 2.5 | 270° | pcb:pad-grid | derived |
| resistor | `divider-r10k` | 61.5 to 68.5 | -103.8 to -101.2 | 18.6 to 21.1 | 7 x 2.5 x 2.5 | 0° | pcb:pad-grid | derived |
| resistor | `divider-r22k` | -81 to -74 | -111.2 to -108.8 | 18.6 to 21.1 | 7 x 2.5 x 2.5 | 180° | pcb:pad-grid | derived |
| DT 6-way receptacle, legs (cable end) | `dt6p` | -147.1 to -122.9 | 257.5 to 303.4 | 34.6 to 55.4 | 24.2 x 45.9 x 20.8 | 0° | leg:inline-dt-axis | derived, maker data sheet |
| DT 6-way plug, legs (heron side) | `dt6s` | -146.4 to -123.6 | 296.4 to 327.4 | 35.9 to 54.1 | 22.9 x 30.9 x 18.2 | 0° | dt6p:mate | conflicting sources, derived, maker data sheet |
| DT 8-way receptacle, mast (cable end) | `dt8p` | 111.8 to 148.2 | -303.2 to -257.5 | 37.3 to 62.7 | 36.5 x 45.7 x 25.4 | 0° | mast:inline-dt-axis | derived, maker data sheet |
| DT 8-way plug, mast (heron side) | `dt8s` | 111.4 to 148.6 | -327.1 to -296.2 | 40.1 to 59.9 | 37.2 x 30.9 x 19.7 | 0° | dt8p:mate | derived, maker data sheet |
| Fan 40 mm, blowing at the 24 V converter | `fan` | -158.5 to -118.5 | 40 to 55 | 7 to 47 | 40 x 15 x 40 | 270° | plate | derived |
| 5 V converter | `five` | 20 to 52 | 34.5 to 81.5 | 7 to 24.8 | 32 x 47 x 17.8 | 270° | plate | shop listing |
| Inline fuse holder of the 5 V converter | `five-inline-fuse` | 161 to 179 | -51 to -17 | 40 to 58 | 18 x 34 x 18 | 0° | X_POS-clip | derived |
| Ground bar | `gnd` | 84.9 to 116.7 | -121.6 to 113.3 | 7 to 26.1 | 31.8 x 234.9 x 19.1 | 90° | plate | conflicting sources |
| 36 V busbar | `hv` | -80.5 to 74.4 | -10.9 to 20.9 | 7 to 45.1 | 154.9 x 31.8 x 38.1 | 0° | plate | conflicting sources, derived |
| PG16 gland, strap button cable | `key` | -35.5 to -4.5 | -167.5 to -121.5 | 64.5 to 95.5 | 31.1 x 46 x 31.1 | 0° | Y_NEG-wall | derived |
| PG16 gland, leg cable | `leg` | -150.6 to -119.5 | 121.5 to 167.5 | 29.4 to 60.5 | 31.1 x 46 x 31.1 | 180° | Y_POS-wall | derived |
| Low-voltage disconnect | `lvd` | -41 to 31.5 | -63.8 to -16.4 | 7 to 35 | 72.5 x 47.4 x 28 | 180° | plate | maker data sheet |
| Main fuse | `main-fuse` | 134.8 to 145.2 | -24.1 to 14.1 | 53.3 to 63.7 | 10.3 x 38.1 x 10.3 | 0° | main-holder:fuse-seat | maker data sheet |
| Main fuse holder | `main-holder` | 131.1 to 148.9 | -44.2 to 34.2 | 14.5 to 75.5 | 17.8 x 78.5 x 61 | 180° | main-rail:rail-line | maker data sheet |
| DIN rail of the main fuse holder | `main-rail` | 122.5 to 157.5 | -40 to 30 | 7 to 14.5 | 35 x 70 x 7.5 | 90° | plate | derived |
| PG16 gland, mast cable | `mast` | 114.5 to 145.6 | -167.5 to -121.5 | 34.5 to 65.5 | 31.1 x 46 x 31.1 | 90° | Y_NEG-wall | derived |
| Arduino Nano ESP32 | `nano` | 10.9 to 54.1 | -93.9 to -76.1 | 18.6 to 37 | 43.2 x 17.8 x 18.4 | 90° | pcb:pad-grid | derived |
| 9 V converter | `nine` | -106.2 to -81.2 | 62.2 to 120.2 | 7 to 27 | 25 x 58 x 20 | 90° | plate | estimate |
| Control perfboard | `pcb` | -91.3 to 81.3 | -121 to -69 | 17 to 18.6 | 172.7 x 52.1 x 1.6 | 0° | plate | derived |
| Sense resistor at the 36 V busbar | `sense-resistor` | 47 to 50.3 | 25 to 37 | 27.6 to 30.9 | 3.3 x 12 x 3.3 | 0° | hv:sense-seat-4-out-y | estimate |
| Level shifter 1 | `shifter-1` | -36.3 to -28.7 | -112.2 to -92.8 | 18.6 to 28.6 | 7.6 x 19.3 x 10 | 270° | pcb:pad-grid | derived |
| Level shifter 2 | `shifter-2` | 20.4 to 39.6 | -113.8 to -106.2 | 18.6 to 28.6 | 19.3 x 7.6 x 10 | 180° | pcb:pad-grid | derived |
| Main switch | `switch` | 50.4 to 69.6 | 85.3 to 131.5 | 38.2 to 89.9 | 19.2 x 46.1 x 51.7 | 270° | Y_POS-wall | conflicting sources, derived |
| USB-C panel socket | `usb` | 18 to 42 | -131.5 to -109.5 | 53 to 77 | 24 x 22 x 24 | 0° | Y_NEG-wall | derived, shop listing |
| 24 V converter | `wg` | -170.5 to -96.5 | -78 to -4 | 7 to 42 | 74 x 74 x 35 | 270° | plate | derived, maker data sheet |

Exact values and every single solid: `design/components.csv`, `design/geometry.json`.

## 4. Mounting holes in the plate

| Part | Hole | X | Y |
| --- | --- | --- | --- |
| Zulkit enclosure 400x300x180 | plate-hole-0 | -165 | -114 |
| Zulkit enclosure 400x300x180 | plate-hole-1 | -165 | 114 |
| Zulkit enclosure 400x300x180 | plate-hole-2 | 165 | -114 |
| Zulkit enclosure 400x300x180 | plate-hole-3 | 165 | 114 |
| Fuse block, 4 branches (24 V) | hole-0 | -48.5 | 45.4 |
| Fuse block, 4 branches (24 V) | hole-1 | -48.5 | 110.5 |
| 5 V converter | ear-0 | 36 | 85.5 |
| 5 V converter | ear-1 | 36 | 30.5 |
| Ground bar | hole-0 | 100.8 | -112.1 |
| Ground bar | hole-1 | 100.8 | 103.8 |
| 36 V busbar | hole-0 | -69.75 | 5 |
| 36 V busbar | hole-1 | 63.6 | 5 |
| Low-voltage disconnect | hole-0 | 28.5 | -19.4 |
| Low-voltage disconnect | hole-1 | -38 | -19.4 |
| Low-voltage disconnect | hole-2 | -38 | -60.75 |
| Low-voltage disconnect | hole-3 | 28.5 | -60.75 |
| DIN rail of the main fuse holder | rail-hole-0 | 140 | -29 |
| DIN rail of the main fuse holder | rail-hole-1 | 140 | 19 |
| Control perfboard | standoff-0 | -81.2 | -95 |
| Control perfboard | standoff-1 | -5 | -95 |
| Control perfboard | standoff-2 | 71.2 | -95 |
| 24 V converter | ear-0 | -133.35 | -8.45 |
| 24 V converter | ear-1 | -133.35 | -73.55 |

Centres only. No drill sizes: they depend on the screws. The 9 V converter and the fan have **no known mounting holes**; the inline fuse holder sits in an adhesive clip on the wall whose product is not chosen.

## 5. Openings in the walls

| For | Wall | Along the wall | Height above inner floor | Hole | Note |
| --- | --- | --- | --- | --- | --- |
| PG16 gland, battery cable | Y_POS | 140 | 40 | 22.7 mm |  |
| Pressure breather M12 | Y_NEG | -100 | 75 | 12 mm |  |
| PG16 gland, strap button cable | Y_NEG | -20 | 80 | 22.7 mm |  |
| PG16 gland, leg cable | Y_POS | -135 | 45 | 22.7 mm |  |
| PG16 gland, mast cable | Y_NEG | 130 | 50 | 22.7 mm |  |
| Main switch | Y_POS | 60 | 55 | 13.09 mm |  |
| USB-C panel socket | Y_NEG | 30 | 65 | 24.3 mm | round hole with one flat side: only the part inside x 19.35 to 43.15 mm is cut away |

Whether each fitting clamps the real wall is unknown. Measure first (checklist B1, B8 to B11).

## 6. Wiring

43 wires, 20.1 m on the model, 13 crimp splices. The maker's leads of the converters are used as far as they reach. Lengths follow the drawn route and contain **no working allowance**; do not cut by this table.

**The routes are proven clear, but they are not tidy yet.** They contain 807 bends and detours, and the highest wire reaches Z = 156.1 mm. The wanted harness style (straight, mostly right-angled runs, common paths, short wires) is not reached. A tidy-up pass is worth doing before anyone builds from it.

| Wire | From | To | AWG | Colour | Length mm | Crimps | Status |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `audio-star-return` | gnd:screw-a2 | pcb:audio-return | 22 | black | 273 | 0 | proven together |
| `bat-fuse` | battery-receiver:positive | main-holder:line | 12 | red | 195 | 0 | proven together |
| `bat-lvd` | battery-receiver:negative | lvd:b-minus | 12 | black | 675 | 0 | proven together |
| `branch-body` | branch-block:out-4 | dt8p:c1 | 16 | red | 710 | 0 | proven together |
| `branch-leg-l` | branch-block:out-1 | dt6p:c1 | 16 | red | 671 | 0 | proven together |
| `branch-leg-r` | branch-block:out-2 | dt6p:c2 | 16 | red | 685 | 0 | proven together |
| `branch-neck-head` | branch-block:out-3 | dt8p:c8 | 16 | red | 631 | 0 | proven together |
| `fan-return` | fan:minus | gnd:screw-a8 | 20 | black | 427 | 0 | proven together |
| `fan-supply` | pcb:fan-feed | fan:plus | 20 | blue | 420 | 0 | proven together |
| `five-input-protected` | five-inline-fuse:b-plus | five:in-plus | 18 | red | 413 | 1 | proven together |
| `five-input-return` | gnd:screw-b10 | five:in-minus | 16/18 | black | 297 | 1 | proven together |
| `five-logic` | five:out-plus | pcb:five-rail | 18/20 | blue | 333 | 1 | proven together |
| `five-output-return` | gnd:screw-a5 | five:out-minus | 20/18 | black | 268 | 1 | proven together |
| `fuse-switch` | main-holder:load | switch:line | 12 | red | 798 | 0 | proven together |
| `hv-five` | hv:stud-1 | five-inline-fuse:a-plus | 16/18 | red | 530 | 1 | proven together |
| `hv-nine` | hv:stud-3 | nine:in-plus | 16 | red | 505 | 1 | proven together |
| `hv-sense` | sense-resistor:b | pcb:sense | 22 | orange | 334 | 0 | proven together |
| `hv-wg` | hv:stud-2 | wg:in-plus | 12 | red | 407 | 1 | proven together |
| `leg-data` | pcb:leg-data | dt6p:c4 | 20 | blue | 598 | 0 | proven together |
| `leg-return` | gnd:screw-b8 | dt6p:c3 | 16 | black | 810 | 0 | proven together |
| `logic-star-return` | gnd:screw-b9 | pcb:logic-return | 20 | black | 429 | 0 | proven together |
| `lvd-gnd` | gnd:stud-2 | lvd:l-minus | 12 | black | 392 | 0 | proven together |
| `lvd-hv` | lvd:l-plus | hv:stud-4 | 12 | red | 594 | 0 | proven together |
| `mast-body-data` | pcb:body-data | dt8p:c3 | 20 | blue | 474 | 0 | proven together |
| `mast-head-data` | pcb:head-data | dt8p:c5 | 20 | blue | 373 | 0 | proven together |
| `mast-neck-data` | pcb:neck-data | dt8p:c4 | 20 | blue | 413 | 0 | proven together |
| `mast-return` | gnd:screw-b2 | dt8p:c2 | 16 | black | 472 | 0 | proven together |
| `mast-spk-minus` | pcb:spk-minus | dt8p:c7 | 20 | grey | 593 | 0 | proven together |
| `mast-spk-plus` | pcb:spk-plus | dt8p:c6 | 20 | grey | 572 | 0 | proven together |
| `nano-star-return` | gnd:screw-b1 | pcb:nano-return | 22 | black | 339 | 0 | proven together |
| `nine-input-return` | gnd:screw-a4 | nine:in-minus | 16 | black | 504 | 1 | proven together |
| `nine-output-return` | gnd:screw-a10 | nine:out-minus | 22 | black | 406 | 1 | proven together |
| `nine-vin` | nine:out-plus | pcb:vin | 22 | violet | 373 | 1 | proven together |
| `strap-common` | pcb:key5 | strap-buttons:key5 | 22 | black | 440 | 0 | proven together |
| `strap-d10` | pcb:key3 | strap-buttons:key3 | 22 | yellow | 359 | 0 | proven together |
| `strap-d11` | pcb:key4 | strap-buttons:key4 | 22 | yellow | 429 | 0 | proven together |
| `strap-d6` | pcb:key1 | strap-buttons:key1 | 22 | yellow | 392 | 0 | proven together |
| `strap-d7` | pcb:key2 | strap-buttons:key2 | 22 | yellow | 353 | 0 | proven together |
| `switch-lvd` | switch:load | lvd:b-plus | 12 | red | 777 | 0 | proven together |
| `usb-data` | nano:usb | usb:tail |  |  | 289 | 0 | proven together |
| `wg-block` | wg:out-plus | branch-block:feed | 14 | red | 325 | 1 | proven together |
| `wg-input-return` | gnd:stud-1 | wg:in-minus | 12 | black | 499 | 1 | proven together |
| `wg-output-return` | gnd:screw-a3 | wg:out-minus | 14 | black | 328 | 1 | proven together |

### Unresolved places

None. The joint proof covers wires, crimps and parts at rest; distances of crimps to parts and the movement of plugs and cable slack were judged by the validator, which found no fault there either.

## 7. Pin assignment

DT 8 (mast) and DT 6 (legs), box side. Mating pins have the same number on the heron side. Main fuse 10 A; branch fuses: body 4 A, neck and head 3 A, each leg 1 A.

| Connector | Pin | Carries | Wire | Colour | Other end |
| --- | --- | --- | --- | --- | --- |
| DT8P | 1 | +24 V body (fused) | branch-body | red | branch-block:out-4 |
| DT8P | 2 | ground, mast | mast-return | black | gnd:screw-b2 |
| DT8P | 3 | data line, body | mast-body-data | blue | pcb:body-data |
| DT8P | 4 | data line, neck | mast-neck-data | blue | pcb:neck-data |
| DT8P | 5 | data line, head | mast-head-data | blue | pcb:head-data |
| DT8P | 6 | speaker + | mast-spk-plus | grey | pcb:spk-plus |
| DT8P | 7 | speaker - | mast-spk-minus | grey | pcb:spk-minus |
| DT8P | 8 | +24 V neck and head (fused) | branch-neck-head | red | branch-block:out-3 |
| DT6P | 1 | +24 V left leg (fused) | branch-leg-l | red | branch-block:out-1 |
| DT6P | 2 | +24 V right leg (fused) | branch-leg-r | red | branch-block:out-2 |
| DT6P | 3 | ground, legs | leg-return | black | gnd:screw-b8 |
| DT6P | 4 | data line, legs | leg-data | blue | pcb:leg-data |
| DT6P | 5 | sealing plug, no contact |  |  |  |
| DT6P | 6 | sealing plug, no contact |  |  |  |

All other terminals: `design/pinouts.csv`.

**Unverified pin geometry.** In the model, the two halves of each DT connector do not face each other pin to pin: one half is mirrored (box-side pin 1 lies opposite heron-side pin 8 on the DT 8 and pin 6 on the DT 6). The pin positions were inferred, and which half is wrong is not verified. **The numbers moulded on the real connectors count.** If the box side turns out to be the mirrored one, the 12 wires in front of the connectors change places by up to 17 mm, outside the box, and the check must run again.

## 8. Bill of materials

`design/bom.csv` lists what the model contains with quantities and wire lengths. It is **not an order list**. Not chosen or not in the data: crimp splices, ring terminals, end sleeves, screws and spacers, the clip of the fuse holder, cable clamps, the 3 mm aluminium plate under the 24 V converter, the fan, the inline fuse holder's exact type, the perfboard, the DIN rail, cable sleeves.

## 9. What was checked, and what that means

| Check | Result |
| --- | --- |
| Layout validator, all rules | 1 of 36 checks fail, the rest finds no fault; almost everything rests on unmeasured dimensions (`validation/validation.json`) |
| Joint proof of the routes | 43 of 43 wires certified together; 0 pairs open (`validation/joint.json`) |
| Cross-check by sampling points | no finding; what it covers and skips is listed in `docs/checks.md`. Sampling proves nothing about what it skips |
| Test suite of the program | 1262 of 1276 tests pass, 14 fail; the failures concern the route finder and the wide search, not the checks of this layout |
| Blender script | tested against a stand-in only, never in real Blender |
| GLB file | read back separately, every solid matches `geometry.json` |
| Hardware | **nothing**: no part measured, no circuit built, nothing powered |

### Values that fail

| Check | Between | Found | Required | Unit |
| --- | --- | --- | --- | --- |
| Ground wire as thick as its plus wire | five-input-protected / five-input-return | 16 | 18 | AWG |

For the ground wire, found and required are wire gauges; a smaller AWG number is a thicker wire.

### Known conflicts, independent of the routes

- **24 V converter:** its label says 18 to 40 V input, the battery reaches 42 V when full. The user accepted this for the drawing only; it stays an engineering failure.
- **5 V converter input:** the plus side is 18 AWG from the fuse holder on, the ground wire has a 16 AWG extension. The rule asks for equal gauges, so the check fails. Here the ground wire is the thicker one. Whether that is acceptable is a decision for the user, not made yet.
- **Cut-off voltage of the low-voltage disconnect** is not decided (30.0, 32.1, 34.2 or 36.3 V).
- Short-circuit current of the battery, inrush and fuse selectivity are unknown.
- **Heat:** estimates put the 24 V converter above 60 °C with the fan off, and full sun alone may bring the air in the box to 53 to 64 °C. Nothing is measured.
- **7 A battery limit:** decided, but nothing in the design enforces it yet.
- **Main fuse and main switch:** which one opens first in a short circuit is not shown, nor that the switch survives closing onto the converters. The maker has not confirmed its sealing.
- **Main fuse holder:** fine-strand wire is not on its approved list.
- **9 V and 5 V converters:** only shop pages give their voltage range.
- **DT connectors:** 16 AWG wire fits only if its insulation is 3.05 mm or thinner.

### Where the dimensions come from

Solids of the model by origin of their dimensions: derived 244, maker data sheet 45, estimate 36, conflicting sources 5, shop listing 5. A solid can count more than once. **Measured on the real part: 0.**

## 10. Missing in the model

- Battery, battery adapter and the strap buttons: position and size are unknown, so only the cable ends are there.
- Sleeves and clamps of the outside cables, screws, washers, nuts, cable ties, labels.
- Real shapes: parts are boxes and cylinders of the outer size, not detailed shapes. Rounded box corners, ribs and seals are missing.
- The far side of the DT connectors is drawn hanging straight in the air; on the backpack it will lie differently.
- Sagging and stiffness of the wires.

## 11. Before anything is built

1. Decide the open questions in section 9, first of all the 24 V converter and the gauge of the 5 V ground wire.
2. Measure the parts: `measurement-checklist.md`, first the box and the wall fittings (B), then wires and converters (C).
3. Enter the measured values, check again; the layout may change.
4. Heat and electrical tests on the bench by someone experienced with 40 V lithium batteries.
