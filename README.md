# TeleGlove

Deployment software for a modular teleoperation glove using ROBOTIS DYNAMIXEL
XL330 motors. The project provides reusable motor and calibrated servo APIs,
MuJoCo glove previews, a real-to-simulation / simulation-to-real bridge, and an
experimental single-index-finger feedback demo.

## Repository structure

```text
.
├── asset/
│   ├── config/servos.json       # Motor IDs, calibration, directions and limits
│   ├── teleglove/
│   │   ├── four_finger/          # Calibrated model and meshes
│   │   └── five_finger/          # Model with thumb; preview only
│   ├── robots/tiangong/         # TG2 robot models and meshes
│   └── doglove/                 # Downloaded DOGlove models; meshes in meshes/
├── src/
│   ├── driver/                  # DYNAMIXEL bus and XL330 motor driver API
│   ├── servo/                   # Calibrated servo configuration and calibration
│   ├── simulation/              # Reference pose, linkage, bridge and feedback helpers
│   └── utils/                   # Shared paths and diagnostic plotting
├── tests/
│   ├── simulation/              # Actual viewer loops, bridge and feedback experiments
│   ├── calibration.py           # Interactive hardware calibration entry point
│   ├── test_motor_connection.py # Runnable read-only connection diagnostic
│   ├── test_state_feedback.py   # Runnable read-only live motor plots
│   └── test_*.py                # Automated offline tests, including driver tests
├── environment.yml
├── pyproject.toml
└── pytest.ini
```

Reusable drivers and simulation helpers live in `src/`. The actual simulation
programs and viewer loops live in `tests/simulation/`, alongside diagnostics and
automated tests under `tests/`; model data stays in `asset/`. Asset paths resolve
relative to the checkout, independently of the current working directory.

## Environment setup

Run these commands from the repository root:

```bash
conda env create -f environment.yml
conda activate teleglove_deployment
python -c "import driver, servo, mujoco; print('TeleGlove imports OK')"
```

The environment uses Python 3.11 and includes NumPy, pyserial, DYNAMIXEL SDK,
MuJoCo, Matplotlib, and pytest. It installs this checkout in editable mode, so
`driver`, `servo`, `simulation` helpers, and `utils` are directly importable. Keep the
checkout available; its models and calibration files are loaded from `asset/`.
For an existing environment:

```bash
conda env update -n teleglove_deployment -f environment.yml --prune
```

## Callable driver and servo APIs

`driver` exposes `DynamixelBus`, `XL330Driver`, `MotorConfig`, `OperatingMode`,
`Register`, and `SimulatedBus`. `servo` exposes `load_config`, `save_config`,
`motor_configs`, and `open_driver` for the calibrated glove mapping.

This example runs entirely offline:

```python
from servo import load_config, motor_configs, open_driver

config = load_config()
motors = motor_configs(config)
with open_driver(motors, config["device"], config["baudrate"], simulate=True) as driver:
    print(driver.read_angles())
```

Use `simulate=False` to connect to the configured serial device. Opening the
driver does not enable torque. Position control uses explicit configuration,
`enable_torque()`, and `command_angles({motor_id: radians})`; closing the driver
attempts to disable the motors it enabled. See the [driver API](src/driver/README.md)
and [servo API](src/servo/README.md) for details.

## Simulation programs

From the repository root with `teleglove_deployment` active:

```bash
# Four-finger glove: sidebar controls, EF-horizontal reference pose
python tests/simulation/view_teleglove_four_finger.py

# Five-finger glove with thumb: mechanism preview only
python tests/simulation/view_teleglove_five_finger.py

# Single-index virtual-wall feedback demo, without hardware
python tests/simulation/haptic_demo.py

# Imported Tiangong TG2 target model
python -m mujoco.viewer --mjcf=asset/robots/tiangong/tg2_inspirehand.xml
```

In the glove previews, Space pauses/resumes, Backspace resets the model, and
Shift+Tab toggles the right panel. Expand **Control** for joint targets in radians.
The four-finger model has eight controls: abduction and servo-horn rotation for
each finger. Its remaining linkage joints follow through closed-loop constraints.
Mass and inertia are approximate; these previews are for mechanism inspection.

See the [four-finger model and feedback guide](asset/teleglove/four_finger/README.md),
[five-finger model guide](asset/teleglove/five_finger/README.md), and
[Tiangong model notes](asset/robots/tiangong/README.md).

## Hardware diagnostics and calibration

Connect the serial adapter and close other applications using its port.
The default diagnostics scan motor IDs 0–10 at 1,000,000 baud:

```bash
python tests/test_motor_connection.py --device /dev/ttyUSB0
python tests/test_state_feedback.py --device /dev/ttyUSB0
```

Both diagnostics are read-only and accept `--simulate` for offline use. The
reusable CLI is also available as `python -m driver check --simulate --ids 2 3 4 5`.
If the Linux device cannot be opened, check serial group membership and device
permissions; a common setup is `sudo usermod -aG dialout "$USER"`, followed by
logging out and back in.

To calibrate the physical glove:

```bash
python tests/calibration.py
```

Calibration records the EF-horizontal zero and available motion limits in
`asset/config/servos.json`, preserving configured motor IDs, joint mappings,
and directions. The current flexion mapping is index ID 2, middle ID 3,
ring ID 4, and little ID 5. Abduction is controlled only in simulation.

## Physical glove and simulation bridge

```bash
# Torque off: physical glove motion drives the virtual glove
python tests/simulation/servo_bridge.py real2sim

# Torque on: home to the reference, then follow simulation sliders
python tests/simulation/servo_bridge.py sim2real

# Read settings only; no viewer or register writes
python tests/simulation/servo_bridge.py sim2real --settings-only
```

The sim2real bridge uses calibrated motion limits, gradual homing, and a default
70 mA current cap in current-based position mode. It releases torque and restores
temporary current settings on normal exit. See the four-finger guide for tuning
and recovery details.

The feedback demo connects only to the index motor when explicitly requested:

```bash
python tests/simulation/haptic_demo.py --hardware
```

Space enables/releases feedback. This is an experimental geometric virtual wall,
with a default 70 mA cap and 500 mA/rad stiffness; it is not calibrated finger-force
measurement. The five-finger model is not calibrated for the hardware bridge.
Tiangong assets are present; glove-to-robot-hand mapping and a combined control
loop remain future work.

## Automated tests

```bash
python -m pytest -q
```

Pytest discovers the automated tests under `tests/` and imports code from `src/`.
The suite uses simulated motor buses and headless MuJoCo models; it does not
connect to physical motors or launch interactive viewers.

## DOGlove assets and attribution

The hardware layer was adapted from DOGlove. Downloaded DOGlove models are in
`asset/doglove/`, with a single mesh set in `asset/doglove/meshes/`. Preview them with:

```bash
python -m mujoco.viewer --mjcf=asset/doglove/DOGlove-v3.xml
```

See [DOGlove model notes](asset/doglove/README.md) for the source commit, license,
and layout changes. Tiangong likewise keeps its only mesh copies in
`asset/robots/tiangong/meshes/`. Attribution is preserved in
`src/driver/LICENSE.DOGlove` and the asset notes.
