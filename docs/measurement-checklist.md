# Measurement checklist

Status: 27 December 2026. Every value in "The layout assumes" comes from a listing, a drawing or an estimate. None has been measured. Write your value next to it with the date and how you measured it.

**Work with the battery removed** for parts A to D. Parts E and F need power: have someone do them who is experienced with 40 V lithium batteries, on the bench, never on a person.

The layout is only a drawing until these are done. It does not approve drilling, buying, powering or wearing anything.

**Many parts were not bought yet on 22 December 2026**, the date of the last parts tracker: the box, glands, both DT connector kits, switch, fuse and holder, cutoff board, bus bars, 9 V converter and most of the wire. You can only do those rows once you have the part. You already have the 24 V and 5 V converters, so D1, D2 and C8 can be done for them now.

## A. Pin 6 of the leg connector (DT 6)

Settled on 26 December 2026 (D-20): **the pin stays empty, with a sealing plug (114017-ZZ) in both connector halves.** There is nothing to measure.

If you ever get a leg harness that has a wire on pin 6, find out with a continuity test where it goes before you connect it.

## B. Before drilling the box or buying more fittings

### Box

| # | Measure | The layout assumes | Yours |
| --- | --- | --- | --- |
| B1 | Wall thickness at each planned hole, all four sides | Unknown. The 3 mm typed in the form were not measured | |
| B2 | Lid and floor thickness | Unknown | |
| B3 | Inside length and width **at the floor** and **at the rim** | 364 × 263 mm from the floor up to 114 mm (our inference); the lid part above narrows | |
| B4 | Inside height with the lid closed | 165 mm | |
| B5 | Mounting plate: length, width, thickness, and height of its top face above the floor | 364 × 263 × 3.5 mm, top at 7 mm | |
| B6 | Plate screws: position and head height | Four, at 330 × 228 mm centres | |
| B7 | Open the lid fully and close it again: does it move freely against its own box, how far does it swing, and what does it touch near the hinge? The program does not check this | Hinge on a long side, opens past 90° | |

If B3 is smaller than 364 × 263 mm anywhere between the plate and 114 mm, the layout must be redone.

### Fittings in the wall

For each fitting, measure the **thinnest and thickest wall it can clamp**. That range must contain B1.

| # | Fitting | Also measure | The layout assumes | Yours |
| --- | --- | --- | --- | --- |
| B8 | Four PG16 glands | Nut size and thickness, washer, bore, how far each side sticks out | 10 mm inside, 30 mm outside, 14 mm bore | |
| B9 | USB socket | Flange, gasket, nut, depth behind the wall with the tail | 24.3 mm D-shaped hole, 30 mm deep | |
| B10 | Master switch (Carling AM1) | Panel range, O-ring height, depth behind the panel | 46.15 mm body, terminals at 56.11 mm | |
| B11 | Vent | Hole size, thread length, nut | 12 mm hole, 10 mm inside | |

## C. Before cutting wire

| # | Measure | The layout assumes | Limit | Yours |
| --- | --- | --- | --- | --- |
| C1 | Outside diameter of the 16 AWG wire for the DT connectors | 2.90 to 3.05 mm | **3.05 mm at most** (D-11) | |
| C2 | Outside diameter of the 12, 14, 20 and 22 AWG wire and the USB lead | 4.5, 3.5, 1.8, 1.7 and 4.0 mm | Thicker wire needs wider bends (6 × diameter) | |
| C3 | Printed voltage rating of every wire | Unknown | Must cover 42 V | |
| C4 | Sleeve or jacket diameter at each gland | Mast 12, battery 12, leg 11, strap buttons 9 mm | 8.5 to 14 mm | |
| C5 | Distance from the gland face to the DT connector, mast | 120 mm | **103 mm at least** | |
| C6 | Same, legs | 120 mm | **99 mm at least** | |
| C7 | Slack you can pull out of each loop with the gland cap and clamp loosened | 30 mm | How much you need is still open (Q10) | |
| C8 | Length, exit side and colour order of the converter leads | 24 V: 127 mm, 9 V: 250 mm, 5 V: 155 mm, all four on one long side (you confirmed the side) | Do not cut or remove the lever connectors before C8 is done. They will be removed (D-22) | |
| C9 | Cable length outside the box: battery, mast, legs, strap buttons, USB | Unknown | Needed for every cut length | |
| C10 | Mated length of the DT 8 and DT 6 pairs | From drawings | | |
| C11 | Cable clamps for the mast and leg bundles: size, screws, and what they fasten to | A free space 20 mm wide, 30 to 40 mm behind the inner wall. No clamp has been chosen | Mast: within 100 mm of the gland (H-53) | |
| C12 | Inline fuse holder of the 5 V converter: length, width and height with its cap, length of both leads, where they leave | 34 × 18 mm, 40 mm high with the cap, read from shop photos | It must fit flat on the inner side wall | |
| C13 | Clip that holds this fuse holder: product, size, adhesive for 60 °C, vibration | Not chosen | | |
| C14 | Crimp splices: product, outside diameter and length after shrinking, wire sizes | 42 mm long, 8 mm thick, 13 pieces | A thicker or longer crimp changes the routes | |
| C15 | Mounting of the 9 V converter and of the fan: hole positions or other fastening | Unknown | Needed before the plate is drilled | |
| C16 | DT connectors: look at the wire side of both halves and note where the moulded numbers 1 to 8 and 1 to 6 are | Inferred. In the model one half of each pair is mirrored | Pin 1 must meet pin 1 | |

The real wall may be up to 10 mm further out than drawn, so each wire that leaves the box may need up to 10 mm more than the drawing says.

## D. Before mounting the parts

| # | Check | Why | Result |
| --- | --- | --- | --- |
| D1 | Read and photograph the full label of the 24 V, 9 V and 5 V converters | The 24 V converter's documented input ends at 40 V; a full battery reaches 42 V. Its rating stays **failed** until a label or maker document says otherwise | |
| D2 | Size, mounting holes and heights of all three converters | 24 V: 74 × 74 × 32 mm plus fins. 9 V: 58 × 25 × 20 mm. 5 V: 47 × 32 × 17.8 mm | |
| D3 | Low-voltage cutoff board: size, terminal order, and which side it switches | Must be the bare D-1115C, 72.5 × 47.35 × 28 mm, not the enclosed D-1021 | |
| D4 | Do your 12 AWG ferrules fit the cutoff board and the fuse holder? | Fine-strand wire is not on the holder's approved list | |
| D5 | Sense resistor with its shrink sleeve at the HV stud | **3.7 mm diameter at most.** The drawn gap to the cover is only 0.45 mm | |
| D6 | Ring terminals under the bus bar covers: tongue width and stack height | Must fit the cover slots | |
| D7 | Maker, part number and voltage rating of the four branch fuses | Unknown | |
| D7a | Maker and current limit of every ring lug, ferrule and crimp splice you use | They must carry at least 10 A on the battery side, 9 A on the 24 V feed and return, 7 A on the mast return and 2 A on the leg return | |
| D8 | Fan: size, holes, voltage, current and air flow direction | 40 × 40 × 15 mm | |
| D9 | Control board: hole positions, standoff height, height of the USB socket, travel of the SD card | 172.7 × 52.1 mm board | |
| D10 | Mounting screw heads | 8.2 mm wide and 2.9 mm high at most | |
| D11 | Can your screwdriver reach every terminal straight down with the lid open? | Free columns of 6 to 16 mm diameter are drawn | |
| D12 | 5 V converter: distance of each wire from the middle of the long side, and its height above the base | 11.8 and 17.4 mm from the middle, 15.3 mm high; read from shop photos | |
| D13 | 5 V converter: width over the mounting ears, and where the screws sit | 63 mm over the ears, screws 53 mm apart; read from shop photos | |
| D14 | Fuse holder in the red wire: size with cap closed, and the wire length on both sides of it | 48 × 18 × 40 mm, 71 mm of wire to the converter, 37 mm behind it; read from shop photos | |
| D15 | Adhesive clip for that fuse holder: does it hold on the real wall, also warm and after shaking the box? | Foot 20 × 13 mm, 3 mm thick, no hole; not chosen yet | |

## E. Before connecting power

| # | Measure or obtain | Limit |
| --- | --- | --- |
| E1 | Battery voltage when fully charged | 42 V at most |
| E2 | Continuous battery current at the brightness limit. This needs a working **DC** ammeter; yours could not measure amps on 6 December, and the clamp meter in the parts list reads AC only | **7 A at most** (D-9). Nothing in the box enforces this | 
| E3 | Which current the battery's own protection allows, and for how long | Unknown |
| E4 | Current surge when the switch closes | The switch maker gives no data for very short surges |
| E5 | Highest short-circuit current of the battery and wiring | Must be below what the main fuse and holder can interrupt |
| E6 | Carling's written answer on sealing and DC switching for this exact switch | Needed before buying (D-7). No one contacts Carling without your instruction |
| E7 | Cutoff and reconnect voltage actually set on the board | Options are 30.0, 32.1, 34.2 and 36.3 V |

## F. Before anyone wears it

Do these with the box closed, still air, and the wearer's side blocked. Record the temperature over time.

| # | Test | Limit |
| --- | --- | --- |
| F1 | Brightness limit, fan on, at least 10 minutes | Stop if the 24 V converter's case passes **60 °C** |
| F2 | Brightness limit until steady: fan on, then fan off | Same |
| F3 | Full design load until steady: fan on, then fan off | Same |
| F4 | Worst case: hottest day, full sun | Same |
| F5 | Measured efficiency of the 24 V converter | Unknown; heat grows quickly as it drops |
| F6 | Air temperature at the cutoff board, sound board, 5 V and 9 V converters | Limits of these parts are still open |
| F7 | Temperature of every surface that can touch skin, above all the wearer's back | A limit still has to be chosen and approved |

## G. On the backpack

| # | Measure | Why |
| --- | --- | --- |
| G1 | Position of the straps, frame and battery saddle relative to the box | Unknown, so the layout cannot check whether they block a hand, a cable or the vent |
| G2 | Where the battery cable and the strap button cable end, and the space around those ends | Unknown |
| G3 | Room to unplug the DT connectors, with gloves if you use them | A 70 mm wide hand space is drawn |
