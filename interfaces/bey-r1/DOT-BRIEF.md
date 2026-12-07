# Dot: design a replacement Bey

Design a new Bey body compatible with Switchback's published **bey-r1** coupling. This replaces the default printed Bey, not the launcher drivetrain.

Start with protected-hub.step and reference-bey.step. Retain the exact upper coupling material AND void in the protected envelope. Design the lower body around that hub and keep the documented assembly datum. Do not design a generic Beyblade socket or infer dimensions from the preview image.

The design direction of the body is open; do not assume flight is the objective. Use the actual 5.33:1 launcher and reference inertia as engineering context, not a certified RPM/load allowance. Preserve a coherent torque path from drive surfaces to the body; check balance, spin axis, centre of mass, tip geometry, body clearance and practical PETG manufacture. No surprise purchased screws, bearings, magnets, pins, string or glue. A 0.4mm-nozzle P2S is the manufacturing baseline. No unsolicited test coupons.

Deliver editable source, valid reopened STEP and STL in canonical assembly coordinates, an inspected assembled view with the holder, print orientation/support-removal strategy, and calculated mass/inertia with assumptions. Run check_bey.py and supply the actual report. Separate calculated/CAD-checked/sliced results from physical validation. A pass is interface geometry evidence, not launch performance proof.

Mk 1.1 launcher work remains in progress. Target the explicit versioned Bey interface instead of copying an unlabelled transient holder model.
