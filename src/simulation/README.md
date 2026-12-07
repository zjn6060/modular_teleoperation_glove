# Optional simulation adapters

Install the `simulation` extra to use MuJoCo and NumPy. The hardware library can
be imported and used without these dependencies.

| Module | Responsibility |
| --- | --- |
| `simulation.model` | `ModelSpec` loading/reset and generic geared joint targets |
| `simulation.doglove` | DOGlove model selection |
| `simulation.teleglove.model` | Four/five-finger asset selection and reference coordinates |
| `simulation.teleglove.adapter` | Explicit actuator/motor mapping over `PositionController` |
| `simulation.teleglove.kinematics` | Configurable closed-linkage sphere/box contact solver |

```python
from simulation.model import ModelSpec
from simulation.teleglove.model import model_spec

model, data = model_spec(fingers=4).load()
```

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
