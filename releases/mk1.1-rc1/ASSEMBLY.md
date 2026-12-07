# Switchback Mk1.1-RC1 — functional prototype

This is the selected Mk1.1-RC1 retrofit for the already printed 5.33:1 launcher. It is a functional prototype, not a fit-test kit or a proven physical fix. Only the two files in PRINT are proposed replacement jobs. Do not print the reference source meshes. No replacement rack is included.

## Replacement BOM (13 pieces)
- 2 identical end frames.
- 3 identical tension rods and 3 identical finger-grip nuts, all printed.
- 1 revised hooked output shaft.
- 2 identical spring fingers and 2 identical small printed screws.

Keep the existing three housing sections, three gears, input/middle shafts, rack, Bey, brake shoe and brake cam. Remove the old two collars, loose rotating tie key and old output shaft. No purchased fasteners, bearings, adhesive, magnets or string.

## Printing
Use the included native P2S / 0.4mm PETG projects. They embed 255C nozzle, 75C textured PEI bed, 8mm3/s maximum flow, five walls and 100% zig-zag infill. Plate 01 uses build-plate tree supports; plate 02 has supports disabled and prints the spring fingers on their sides. Do not rotate the fingers upright or insert supports into them. Actual native slicing/reopen and critical spring-bead deposition checks passed. That is not a measured print-fit guarantee.

## One-time retrofit
1. Work on a table with the Bey detached, the rack out, and the brake released. Open the old housing only far enough to replace the output shaft. Keep the existing gear train and its order; this is not a gear rebuild for each launch.
2. Replace the old output shaft with the revised one in the same output gear and journals. The hex, journal and gear interfaces are retained; the fork sits 1.8mm lower. Close and align the three housing sections, with the existing brake shoe and cam seated as before.
3. The spring fingers are a half-turn pair, not mirror parts. Slide each radially into its holder pocket, with its cam nose down toward the Bey. The long thin leaf must remain free above its lower root bridge. Install its matching PRINTED screw upward from below, lightly snug. Do not use a purchased screw or force the thin leaf.
4. Slide an end frame onto each casing end, open socket inward. Seat all three shell end faces before tightening. The raised central lug belongs above the casing; its tie clears the brake-cam stroke.
5. Insert the three printed rods from the front. Their rectangular heads seat in the front frame recesses and prevent rotation. Start all three printed nuts at the rear. Alternate small, even finger turns across all three; seat the middle as well as the outside casing sections. Do not wrench down one side or use pliers for preload. The existing cam must still slide freely in its full reset position.
6. Remove accessible supports/brims and check for remaining support in holder pockets. No gears are reprinted and no new inter-tier gear supports are generated. Do not force a mismatched thread or a bound rack.

## Loading and operating sequence
Hold the existing brake on while attaching the Bey so the shaft cannot simply turn with it. Insert the Bey and twist relative to the holder to its retained stop. Release/reset the brake fully BEFORE pulling the rack. The new cam fingers oppose accidental reverse twist while the Bey hangs. After the pull, the existing manual brake slows the drivetrain so the Bey can overrun/unclock and drop away; this is not a newly automatic release system.

## Acceptance and unresolved items
The design/CAD, access, equilibrium spring paths and native slicing are exercised in the supplied reports. Physical rack pulling, hand retention, brake-triggered release, printed threads, support removal and repeated-cycle performance are NOT certified. The original hard-pull cause remains unisolated; do not interpret a passing nominal planar simulation as a physical fix. This revision lowers the outer tie axes to Z16 mm, adds continuous side webs and reinforces the upper rail. Actual 3D frame comparisons replace the older beam-only estimate; loaded bearing alignment of the complete printed launcher remains unmeasured. Do not pull hard through a bind or launch an unsecured assembly. A supported, low-energy first operation of the actual repaired launcher is necessary; no sacrificial test coupons are proposed.

## Editable source and checks
The source tree preserves the original reference CAD/meshes and the separate retrofit. Units are mm. Python 3.13 was used with the recorded requirements. In source/rigid-underhand/theory-optimization/retention-rescue run coupling_revision.py and mk11/upper_rail_revision.py to build the SELECTED solids; then verify_coupling_nominal.py, test_coupling_access.py and mk11/verify_upper_rail.py. The original clamp_revision.py and clamp-candidate folder are dependency/reference geometry, NOT the selected print. Run mk11/replay_print_candidate.py for the selected frame/coupling elastic capacity replay. fem_spring.py includes an analytic beam control; its fixture is an ideal bonded root with the threaded void filled only inside that constrained region. replay_elastic_release.py uses the supplied solved fields and checks the complete fixed clamp in output-shaft coordinates. These models do not replace physical measurements.
