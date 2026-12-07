# Bey compatibility contract: bey-r1

This contract freezes the canonical Bey mating geometry so a new body can be developed independently of Mk 1.1 launcher refinement. It is a geometry contract, not a claim of physical fit, strength or reliable release.

## Coordinates — do not automatically ground or recenter the design

- All STEP/STL coordinates are millimetres.
- Spin axis: Z through X=Y=0. +Z points toward the launcher.
- Reference Bey top: Z=-8 mm. Integral tip: Z=-35 mm. These are assembly coordinates, not a bed-grounded print pose.
- Entry: 0 degrees. Retained: +30 degrees around +Z by the right-hand rule.
- Release: reverse from +30 toward 0, then depart in -Z.
- The launcher's pull drives the output in -Z rotation; specify rotation mathematically rather than ambiguous viewing-direction labels.
- Legacy holder: canonical Bey translation (0,0,0).
- Current repair holder: canonical Bey translation (0,0,-1.8). **Do not move the socket within the Bey to implement this holder offset.**

## Preserve the mating interface exactly

`protected-hub.step` is an actual cut of the existing Bey, not a guessed socket. `protected-envelope.step` specifies where BOTH material and empty space must match the reference. The envelope is a cylinder of radius 18.05 mm, Z=-18.40 to -7.90 mm. The 18.05 radius is a comparison envelope, NOT a nominal socket dimension or requested clearance.

Use the protected hub directly. Keep the slots, roofs, drive stops, central cavity and spring-detent contact region. Do not fill its voids while fusing your new body. Connect the redesigned body below this region and verify connected material/adequate load paths; a mesh touching at a point is not an engineered root. Upper features outside this envelope must still clear the real launcher.

Deliver an assembly-coordinate STL and STEP separately from any bed-oriented print exports. Never silently normalize units, position or angular phase. `interface.json` records the transforms and reference properties.

## Reference properties — not universal launcher limits

At assumed homogeneous PETG density 1.27 g/cm3, the current reference is 35.544 g, polar inertia approximately 1.007783e-5 kg m2. These are CAD calculations, not measured mass. A new inertia or centre of mass changes acceleration, load and release behaviour. Larger inertia is not automatically incompatible, but has no established performance qualification. Report the complete inertia tensor, centre of mass, dimensions and material assumption for a new design.

## Run the checker

`python check_bey.py candidate.stl --json result.json`

STL is the exercised input path; STEP is also accepted when CadQuery is installed. A candidate must be a consistently wound watertight material body. The checker compares protected material/void, replays loading and twist against BOTH holders, checks axial-retention and drive-stop obstruction controls, checks rotating clearance against the actual housing, and checks seated/hanging detent geometry for the repair preview. Its volume tolerances are serializer tolerances, not permission to change fit clearances.

A pass does NOT certify brake dynamics, contact/friction, strength, printability, balance, impact behaviour or physical operation. It does not replace the launcher's elastic release analysis. Run `selftest.py`: the reference must pass; a 1mm datum error and a filled socket must fail.

A contract change requires a new interface revision. Do not silently alter bey-r1 during Mk 1.1 refinement.
