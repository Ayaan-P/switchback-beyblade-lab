# Switchback Beyblade launcher lab

A print-only 5.33:1 launcher project and a versioned geometry interface for independently designed Beys. **Mk 1.1 is in refinement, not released or physically qualified.** The checked repair candidate is an engineering baseline, not a demonstrated fix for all v1 faults.

## Designing a compatible Bey — start here

- [Bey interface r1](interfaces/bey-r1/README.md): exact coordinate/rotation convention and compatibility contract.
- [Brief for Dot](interfaces/bey-r1/DOT-BRIEF.md).
- [Protected mating hub STEP](interfaces/bey-r1/protected-hub.step) and [reference Bey STEP](interfaces/bey-r1/reference-bey.step).
- [Executable geometry checker](interfaces/bey-r1/check_bey.py) and its [reference result](interfaces/bey-r1/reference-check.json).

The upper mating material **and voids** are the interface; a nominal hole diameter is insufficient. The lower body can be redesigned. The same canonical Bey fits the old holder and the current repair holder, with the documented holder-specific axial placement.

## Launcher sources and evidence

- [Editable source tree](source/rigid-underhand/theory-optimization/retention-rescue).
- [Candidate assembly](assembly.png), [assembly sequence](ASSEMBLY.md), [verification summary](VERIFICATION.json).
- [Mk 1.1 refinement status](MK1.1.md).

The current candidate has positive casing restraint and a retained-hook revision; 13 replacement pieces reuse the existing gears, housing, rack and Bey. It is not a print recommendation until its unresolved functional risks are addressed. Native print jobs are intentionally not stored as approved releases here.

The original hard pull is not conclusively diagnosed. The planar contact bench does not reproduce the observed insertion/pull asymmetry, so it must not be treated as a validated predictor of the physical jam. No numerical energy, speed, fatigue or physical fit certification is implied.

Python geometry-check quick start:

```sh
uv venv .venv
uv pip install --python .venv/bin/python -r interfaces/bey-r1/requirements.txt
.venv/bin/python interfaces/bey-r1/selftest.py
.venv/bin/python interfaces/bey-r1/check_bey.py /path/to/candidate.stl --json candidate-check.json
```

Full CAD/FEA dependencies are recorded in requirements.txt. See PROVENANCE.md for reference geometry/attribution boundaries.
