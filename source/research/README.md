# Experimental routing programs

These programs found and repaired the routes of this layout. They are **research code**: no tests of their own, no stable interface, written for one working folder. They only propose. What counts is the joint proof (`heron_layout/_route_guided.py`) and the validator.

- `joint-solver/`: routes all wires at once in Node.js 24, then removes collisions by rising prices. `node joint-run.mjs TEMPLATE PLACEMENT --seed 1 --out DRAFT` starts from nothing, `--resume DRAFT` goes on from a draft; `prepare-joint.py` makes the template from the data. Its `engine/` is newer than `heron_layout/engine/` and was never merged; the programs expect it as `heron_layout/engine/` in their working folder, next to a copy of `data/`.
- `route-repair/`: programs for the last conflicts, each result kept only after the joint proof. Several read intermediate files that are not in this package; use them as a pattern.

## How this layout came about

1. A start of the placement search, improved by the joint solver.
2. Cut-off board, 36 V busbar and 5 V converter moved together by 3 mm; 24 V converter and fan by 1.5 mm.
3. Cut-off board turned by 180 degrees in place, so that its four wires leave away from the 24 V converter. This removed the conflict that had blocked every earlier layout.
4. Three wires changed places on the 36 V busbar; last crimps moved by a few millimetres.

These steps were chosen by hand from the results. They cannot be replayed from a single seed.

## Continue from here

`source/design/layout.json` is a complete, clear layout. Useful next steps: shorten and straighten the routes, then look for other placements with the cut-off board turned this way. Check every result with `scripts/check_layout.py` and `scripts/run_refuter.py`.
