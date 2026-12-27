# Decisions behind this layout

A short list for readers of the package. All decisions are for the **layout only**: none approves buying, drilling, crimping, powering, building or wearing.

## Decided by the user

| No. | Decision |
| --- | --- |
| D-1 | Wiring schedule changes R1, R3 and R5, and at most 178 mm of unfused battery plus wire inside the box |
| D-2 | CZH-LABS D-1115C as low-voltage disconnect. Its cut-off voltage is still open: 30.0, 32.1, 34.2 or 36.3 V |
| D-3 | 470 kOhm sense resistor directly at the 36 V busbar |
| D-6 | At least 3 mm between parts by nominal size and 2 mm with tolerances; 2 mm extra straight wire at every terminal; 0.25 mm between wires |
| D-7 | Carling AM1-B0-34-625-501-C as main switch, for the layout. To be bought only after the maker confirms sealing and DC switching in writing |
| D-8 | Littelfuse KLKD010 in holder LPSM0001Z on a DIN rail as main fuse. The fit of the fine-strand 12 AWG wire is unverified |
| D-9 | 10 A main fuse, continuous battery current limited to 7 A. How the limit is enforced is open |
| D-10 | 24 V converter on the mounting plate with a small fan inside the box; space for an aluminium plate under it |
| D-11 | DT connector contacts and seals; 16 AWG wire there only if its insulation measures 3.05 mm or less |
| D-12 | 24 V converter used as it is, although its label range of 18 to 40 V does not cover the 42 V of a full battery. **The rating check stays failed** |
| D-13 | Strict exit walls first (mast up, legs down when worn) |
| D-14 | One capped USB panel socket; four PG16 glands for mast, legs, strap buttons and battery |
| D-15 to D-18 | Crimp splices allowed on converter leads, as few as possible; service loops at three glands; provisional layouts allowed if labelled; no space reserved for later wings |
| D-19 | For drawings, assume that the wall fittings fit the unknown wall. Every layout is marked "provisional: wall fit not checked" |
| D-20 | Pin 6 of the DT 6 connector stays empty, with sealing plugs in both halves |
| D-21 | The space for the aluminium plate is T-shaped, 3 mm thick |
| D-22 | The lever connectors of the 5 V converter are removed; its inline fuse stays |

D-15 to D-18 were entered by the supervising assistant at the user's request, not by the user directly. The bend radius of 6 x wire diameter (D-4) was delegated to the program's author.

## Assumed by the program, not decided by the user

| No. | Assumption |
| --- | --- |
| R21 | Inside of the base 364 x 263 mm up to 114 mm height; the real wall may be up to 10 mm further out |
| R22 to R25 | Cable slack of 30 mm; DT connectors 120 mm from the glands; loop spaces; space for a cable clamp that is not chosen |
| R26 | Jumpers on the control board are not drawn |
| R27 | The fan may stand where the aluminium plate would lie |
| R29, R33 | No extra block in front of the 24 V converter, no space for a crimping tool: crimps are made on the bench before the converter goes in |
| R30 | Wire exits, ears and fuse holder of the 5 V converter are read from shop photos |
| R31 | A maker's lead may go straight to its terminal if the fuse ahead protects it |
| R32 | The inline fuse holder sits in an adhesive clip on an inner side wall; the clip is not chosen |
