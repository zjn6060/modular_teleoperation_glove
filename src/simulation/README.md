# Simulation helpers

This package contains reusable helpers. Runnable experiments, argument parsing,
viewer creation, and event loops belong in `tests/simulation/`.

The `simulation.teleglove` modules provide:

- `reference_pose`: load the calibrated four-finger scene and reset the
  EF-horizontal pose used by calibration and simulation.
- `five_finger`: actuator groups and linkage follower mappings.
- `servo_bridge`: real2sim/sim2real callbacks, homing and slew limits, settings
  reports, and temporary current-setting contexts.
- `haptic_feedback`: virtual-wall geometry, kinematic contact limits, current
  calculation, state checks, and hardware setting restoration.

For example:

```python
from simulation.teleglove.reference_pose import SCENE_PATH, reset_reference_pose
from simulation.teleglove.servo_bridge import make_bridge
from simulation.teleglove.haptic_feedback import KinematicWall, VirtualWall
```

Models are stored in `asset/teleglove/four_finger/` and
`asset/teleglove/five_finger/`. Importing a helper does not open a viewer or a
serial connection.
