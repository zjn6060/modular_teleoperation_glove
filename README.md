# TeleGlove

An XL330-based force-feedback glove hardware library with optional MuJoCo
integration. Motor transport, calibrated glove coordinates, control policies, and
simulation adapters have separate responsibilities. Interactive programs and
scenario-specific geometry live under `tests/`.

## Layout

```text
asset/
  config/servos.json              Calibrated motor/joint mapping
  teleglove/four_finger/          Calibrated mechanism
  teleglove/five_finger/          Full mechanism preview with thumb
  doglove/meshes/                 Downloaded DOGlove model meshes
  robots/tiangong/meshes/         Single Tiangong mesh set
src/
  xl330/                         Bus, registers, motor data, driver, hardware sessions
  teleglove/                     Typed config, glove API, calibration, controllers
  simulation/                    Model loading, joint mapping, linkage/contact adapters
  utils/                         Asset paths and optional telemetry plots
tests/
  hardware/                      Bus/motor tests, diagnostics, calibration, bridge
  simulation/                    Viewers, virtual-wall scenario, model/motion tests
```

The hardware packages do not import MuJoCo, NumPy, Matplotlib, or experiment code.
Importing a library never connects to a serial port or enables motor torque.

## Environment and installation

From the repository root:

```bash
conda env create -f environment.yml
conda activate teleglove_deployment
```

For an existing environment after pulling changes:

```bash
python -m pip install -e '.[simulation,visualization,dev]'
```

The core installation is `pip install .`; extras provide MuJoCo/NumPy
(`simulation`), Matplotlib (`visualization`), and pytest/Ruff (`dev`). Wheels
include the model and calibration assets. Editable installs load them from the
checkout; installed wheels use `share/teleglove/asset` beneath the environment.
Set `TELEGLOVE_ASSET_DIR` to use an external deployment asset directory.

## Hardware API

`xl330` exposes the motor transport and control API. `teleglove` adds validated
configuration and logical joint coordinates:

```python
from teleglove import Glove

with Glove.from_file(simulate=True) as glove:
    print(glove.read_joint_angles())
```

`GloveConfig` and `ServoConfig` validate motor IDs, joint names, direction,
encoder limits, finite offsets, and schema version. Several motors may belong to
one finger; motor IDs and logical joint names remain unique. Additional JSON
fields survive round trips for extensions such as sensor or mounting metadata.
Configuration writes use an atomic replacement.

`Glove.command_joint_angles()` takes calibrated joint radians, independent of
MuJoCo actuator gear signs. `Glove.command_joint_currents()` takes signed motor
milliamps. The caller explicitly configures and enables motor torque through
`glove.driver`; opening a glove only validates the connection. Context exit
releases owned torque and reports cleanup failures.

See the [XL330 API](src/xl330/README.md) and
[TeleGlove API](src/teleglove/README.md).

## Controllers and extension points

- **Transport:** implement `xl330.RegisterBus`, or inject `SimulatedBus` for
  offline work. `XL330Driver` provides position/current commands and telemetry.
- **Glove layout:** supply a `GloveConfig` with any nonempty calibrated joint
  set. Joint offsets and motor directions are hardware coordinates.
- **Position control:** `PositionController` owns explicit IDLE, HOMING, READY,
  STOPPED, and FAULT states. `PositionControlOptions` sets homing, arrival
  tolerance, and slew limits. Faults attempt torque release.
- **Force feedback:** `ForceFeedbackController` accepts a `FeedbackLaw` and
  `FeedbackOptions`. Its output is capped, slew-limited motor current. The
  bundled `VirtualWall` is a spring-current law; replace it with another law
  implementing `update(requested, boundary, enabled)`.
- **Calibration:** `ZeroCalibration` accumulates encoder samples and returns a
  new configuration. It has no user-input, serial, file-writing, or simulation
  dependencies; applications choose the reference pose and offsets.
- **Simulation:** `ModelSpec` loads/resets an explicit model;
  `GloveSimulationBridge` maps its actuators to the hardware controller.
  `LinkageContactModel` takes explicit joint and geometry names.

Use `xl330.sessions.current_control_session` for a single-motor current-mode
session, or `uniform_current_limit` for a temporary position-mode current cap.
Sessions verify setting changes and restore the original state with torque off;
they never replay an old position command. Applications own loop scheduling and
session lifetime. Library diagnostics use Python logging.

## Simulation programs

```bash
python tests/simulation/view_teleglove.py --fingers 4
python tests/simulation/view_teleglove.py --fingers 5
python tests/simulation/view_doglove.py
python tests/simulation/haptic_demo.py
python -m mujoco.viewer --mjcf=asset/robots/tiangong/tg2_inspirehand.xml
```

TeleGlove defaults to four fingers. Space pauses/resumes, Backspace resets, and
Shift+Tab toggles the right panel. The four-finger model has eight controls; the
five-finger model has 31 controls and viewer-specific follower behavior. DOGlove
uses a kinematic 21-slider preview; add `--scene` for its alternate scene.

The single-index virtual-wall geometry and sidebar interaction are experiments
under `tests/simulation/`, separate from the reusable hardware controller and
contact solver. Glove masses/inertias are approximate. The five-finger model is
not calibrated for the hardware bridge; glove-to-Tiangong control remains future
work. See the [simulation API](src/simulation/README.md) and model guides under
`asset/`.

## Hardware diagnostics and zero calibration

```bash
python tests/hardware/test_motor_connection.py --device /dev/ttyUSB0
python tests/hardware/test_state_feedback.py --device /dev/ttyUSB0
python tests/hardware/glove_zero_calibration.py
```

Diagnostics are read-only and accept `--simulate`. The motor CLI also supports:

```bash
python -m xl330 check --simulate --ids 2 3 4 5
```

Close other serial-port users before hardware commands. On Linux, serial access
usually requires membership in the device's owning group, often `dialout`.

Zero calibration disables torque, captures the EF-horizontal encoder zero, then
records observed travel while you move each finger. It writes
`asset/config/servos.json`, preserving motor IDs, directions, and extension fields.
The current flexion mapping is index 2, middle 3, ring 4, little 5. No-motion
samples and ranges crossing an encoder wrap are rejected.

## Physical glove and simulation bridge

```bash
python tests/hardware/teleglove_bridge.py real2sim
python tests/hardware/teleglove_bridge.py sim2real
python tests/hardware/teleglove_bridge.py sim2real --settings-only
python tests/simulation/haptic_demo.py --hardware
```

`real2sim` leaves torque off. `sim2real` gradually homes the four calibrated
motors, verifies arrival, then accepts sliders. Its default temporary current cap
is 70 mA in current-based position mode. The feedback demo uses current mode for
the index motor and defaults to a 70 mA cap and 500 mA/rad spring-current law.

Motor current is not calibrated fingertip force. Fault handling and setting
restoration are tested offline; physical performance must be checked on the
assembled glove. See the [four-finger guide](asset/teleglove/four_finger/README.md)
for current settings, homing behavior, and the wall experiment.

## Validation

```bash
python -m pytest -q
ruff check src tests
ruff format --check src tests
```

Tests use simulated buses, a fake SDK, and headless MuJoCo. They cover transport
cleanup, torque lifecycle, configuration persistence, custom joint layouts,
calibration, homing, current limiting, feedback faults, and model integrity.
CI checks Python 3.11 and 3.12. No automated test commands physical motors.

## Attribution

Motor code was adapted from DOGlove; its license is preserved in
`src/xl330/LICENSE.DOGlove`. Downloaded model provenance, licenses, and local
mesh-layout modifications are documented in [DOGlove notes](asset/doglove/README.md)
and [Tiangong notes](asset/robots/tiangong/README.md).
