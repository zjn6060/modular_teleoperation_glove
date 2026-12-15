# Optional simulation adapters

Install the `simulation` extra to use MuJoCo and NumPy. The hardware library can
be imported and used without these dependencies.

| Module | Responsibility |
| --- | --- |
| `simulation.model` | `ModelSpec` loading/reset and generic geared joint targets |
| `simulation.doglove` | DOGlove model selection |
| `simulation.teleglove.model` | Thumb-first preview subsets, original asset selection, reference coordinates |
| `simulation.teleglove.adapter` | Explicit actuator/motor mapping over `PositionController` |
| `simulation.teleglove.feedback_view` | Read-only relative encoder motion for thumb-first previews |
| `simulation.teleglove.lra_sidebar` | Native sidebar pulse triggers routed to an LRA session |
| `simulation.teleglove.kinematics` | Configurable closed-linkage sphere/box contact solver |

```python
from simulation.model import ModelSpec
from simulation.teleglove.model import preview_spec

model, data = preview_spec(fingers=3).load()  # thumb, index, middle
```

`preview_spec(1..5)` takes the first N fingers in thumb/index/middle/ring/little
order and removes omitted mechanisms, controls, and constraints in memory. The
source assets are not rewritten. `model_spec(4)` retains the original calibrated
index/middle/ring/little model for the hardware bridge; `model_spec(5)` loads the
original full assembly.

`RelativeMotorFeedback` maps motors supplied in thumb-first order onto the
preview's default flexion actuators. The owning application disables and verifies
torque first. This adapter captures a startup reference, unwraps incremental
encoder movement, supports direction signs, and clips the displayed motion to
model ranges. It reads telemetry only and rejects torque-on or hardware-error
feedback. It does not use or overwrite the legacy hardware calibration. The
entry point is `tests/hardware/teleglove_bridge.py real2sim` (default IDs 5/3/4).

`preview_spec(fingers=3, lra=True)` additionally creates zero-force site
actuators named `lra_<finger>_pulse` and `lra_stop_all`. They provide native
Control-panel sliders without adding joints or applying mechanical force.
`LraSidebar` detects a rising trigger at 0.5 and rearms below 0.1. It only
queues pulse/stop requests; serial writes and pulse timing belong to the owning
`LraPulseSession`. It never commands an XL330 motor. The interactive bridge
enables these controls when `--lra-device` is supplied.

Use `ModelSpec(path, reference_pose=...)` for another model. The adapter accepts
calibrated servo mappings and requires the configured named reference pose to
exist before enabling position control. Controller state, motor units, current
limits, and register restoration belong to the hardware layer.

`LinkageContactModel` receives passive-joint names, tip/obstacle geometry names,
and a reset function explicitly. It supports a spherical contact proxy against
a fixed box on a connect-constrained linkage; unsupported constraint types are
rejected. It is not a general contact-force simulator.

Viewer loops, last-edited-slider behavior, and the single-index virtual-wall
scene belong in `tests/simulation/`. The physical glove/MuJoCo experiment runs
from `tests/hardware/teleglove_bridge.py`. No production module imports tests or
opens a GUI as an import side effect.
