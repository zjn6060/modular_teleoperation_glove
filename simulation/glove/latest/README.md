# Latest five-finger Onshape model

The default simulation uses the full TactiVector assembly from the local
December 15, 2026 Onshape export, including the revised palm and thumb.
`provenance.json` records its source workspace and export hashes. The raw
`source.urdf` is retained alongside the generated URDF and MuJoCo model.

From the repository root, with the `myglove` environment active:

```bash
python simulation/glove/view_glove.py
python simulation/glove/latest/validate_model.py
python simulation/glove/latest/build_model.py
```

Use the viewer's **Control** sliders, not independent joint sliders, to exercise
the linkage. Backspace restores the exact exported CAD reference. `--legacy`
selects the previous EF-horizontal four-finger model. The `real2sim.py` feedback
viewer uses this TactiVector assembly and a `cad_reference` calibration. The
bidirectional `servo_bridge.py` and the haptic demo use the legacy calibration.

## Controls and constraints

All angles are radians relative to the exported pose, not servo encoder zeros.
The first four ranges are tested preview envelopes inside the passive CAD joint
limits; they are not measured mechanical or hardware safety limits.

| Control | Preview range | Source |
| --- | --- | --- |
| `index_motor` | -0.90 to 0 | Swept mechanism envelope |
| `middle_motor` | 0 to 0.70 | Swept mechanism envelope |
| `ring_motor` | -0.90 to 0 | Swept mechanism envelope |
| `little_motor` | -0.09 to 0.55 | Swept mechanism envelope |
| `thumb_base_pitch` | -1.0472 to 0 | CAD joint limits |
| `thumb_carrier_yaw` | -0.610865 to 0 | CAD joint limits |
| `thumb_motor` | -0.175077 to 1.21899 | CAD joint limits |

There are 34 hinge coordinates but only 7 actuators. Each finger has two closed
chains; the thumb has one. Five pin closures use two connect constraints each,
and four rest-pose welds fix the servo housings to their carriers, restoring the
missing A–D closures in the native export. Rotating horns are attached to input
AB, not to the motor housings. Cylindrical pin translations are locked at their
exported positions. Four abduction axes are locked, matching the supplied CAD
configuration. The five distal fingertip attachment hinges remain passive.

## Fidelity and limits

The mesh geometry and rest transforms come from the CAD export (69 unique STL
meshes). This is a **kinematic mechanism preview**, not a calibrated physical
hand model. CAD mass totals are implausibly small (roughly 0.75 g for the whole
export); small inertia eigenvalues are floored for numerical conditioning.
Gravity and contacts are disabled. Do not infer force-feedback accuracy from
stable simulation or use these slider limits on real servos.

The constraint repair preserves the CAD rest geometry. Soft equality constraints
can have transient error during abrupt commands; tests separately check settled
tracking, housing immobility, passive joint limits, and fingertip movement.
Rebuild with MuJoCo 3.15.0 and NumPy, then run `validate_model.py` and the repository
tests. A different MuJoCo version may serialize mesh/inertia data differently.

For live pose feedback, measure the encoder and servo zeros and directions in
this export's `cad_reference` pose. See the [Real2Sim setup](../README.md#tactivector-real2sim).
