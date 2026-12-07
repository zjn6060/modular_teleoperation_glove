# Calibrated servo API

Import the glove-specific helpers directly:

```python
from servo import CONFIG_PATH, load_config, motor_configs, open_driver, save_config

config = load_config()
motors = motor_configs(config)
with open_driver(motors, config["device"], config["baudrate"], simulate=True) as driver:
    angles = driver.read_angles()
```

`load_config()` and `save_config()` default to `asset/config/servos.json`.
`motor_configs()` converts the saved mapping into `driver.MotorConfig` instances,
including zero, direction, and mechanical limits. `open_driver()` returns an
`XL330Driver` using either a real serial bus or a `SimulatedBus`; the caller owns
its context and explicitly configures/enables torque when needed.

The hardware API is independent of MuJoCo. Calibration imports the reference
pose only in the calibration module; call `servo.calibration.main(argv)` or run
`python tests/calibration.py` from the repository root for interactive calibration.
Reusable simulation helpers live in `src/simulation/teleglove/`. The actual
viewer loops, bridge experiment, and feedback demo live in `tests/simulation/`.
