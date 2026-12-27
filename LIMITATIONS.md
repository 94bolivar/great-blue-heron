# Limits of this package

- **Provisional.** All 43 wires are proven, in the model, to run together without touching each other or any part.
- Dimensions come from maker data, shop listings, derivations and estimates. None was measured.
- Outer shapes only; see section 10 of `docs/design-report.md` for what is missing.
- In the model, the two halves of each DT connector do not face each other pin to pin: one half is mirrored (box-side pin 1 lies opposite heron-side pin 8 on the DT 8 and pin 6 on the DT 6). The pin positions were inferred, and which half is wrong is not verified. **The numbers moulded on the real connectors count.** If the box side turns out to be the mirrored one, the 12 wires in front of the connectors change places by up to 17 mm, outside the box, and the check must run again.
- The Blender script was never run in a real Blender. Check the printed line `size check: all match` and compare with `previews/`.
- Hole positions and wire lengths are not released for drilling or cutting.
- Not checked: the lid swinging against its own box, wire stiffness, strain relief, vibration, water tightness, heat, electromagnetic interference.
