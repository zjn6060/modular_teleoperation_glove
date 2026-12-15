# TeleGlove hardware API

This package has no simulation, plotting, or interactive-input dependency.
All logical joint angles are calibrated radians; current commands are signed
motor milliamps. No constructor enables torque.

## Public interfaces

| Interface | Responsibility |
| --- | --- |
| `GloveConfig`, `ServoConfig` | Immutable validated configuration, JSON extensions, atomic persistence |
| `Glove` | Logical joint names mapped to an injectable XL330 driver |
| `ZeroCalibration` | Capture zero and observed travel from supplied samples |
| `PositionController`, `PositionControlOptions` | Homing state, arrival checks, slew limits, fault release |
| `ForceFeedbackController`, `FeedbackOptions` | Feedback state, arming, cap/slew limits, watchdog, torque release |
| `FeedbackLaw`, `VirtualWall` | Replaceable feedback policy and bundled spring-current law |

```python
from teleglove import Glove, GloveConfig

config = GloveConfig.load()
with Glove(config, simulate=True) as glove:
    print(glove.read_joint_angles())
```

Use `bus=` to inject another `xl330.RegisterBus` implementation. Use
`glove.driver` for deliberate mode/current configuration and torque enable.
Several motors can belong to one finger when their IDs and joint names differ.

`GloveConfig.load()` reads schema version 1 (also accepts existing files without
an explicit version). `save()` atomically replaces the file. `load_config()` and
`save_config()` expose its validated JSON mapping for experiment programs.
`motor_configs()` and `open_driver()` remain useful for lower-level integrations.

`ZeroCalibration(config, reference_pose, offsets)` accepts physical encoder
samples through `capture_zero()` and `observe()`; `result()` produces a new
configuration. The application defines the reference offsets and handles user
input. The interactive program is `tests/hardware/glove_zero_calibration.py`.

For position control, supply one home target and angle interval per motor.
`start()` initializes hold targets and enters HOMING; `update()` advances the
state using a monotonic clock. `stop()` releases torque. Calls after STOPPED or
FAULT are rejected; construct a new controller to restart.

For force feedback, open a driver inside
`xl330.sessions.current_control_session(driver, motor, cap)` before arming. Sessions and feedback
controllers act on their selected motor, so multiple fingers can share one
`XL330Driver` and bus; nest sessions with `contextlib.ExitStack` for a whole glove.
`ForceFeedbackController.update(state, requested, enabled, dt)` calculates and
sends bounded current. Integrations that need a geometry-validation stage can
use `prepare()` followed by `send()`. `stop()` releases torque. A custom
`FeedbackLaw` returns a finite nonnegative current magnitude from
`update(requested, boundary, enabled)`; the controller enforces its own cap and
slew limit regardless of policy output.

Experiments and hardware setup are under `tests/hardware/`; viewers and wall
scene construction are under `tests/simulation/`. Production modules never
import them.

## LRA vibration output

`teleglove.lra` carries the serial protocol from `glove-servo-bridge` commit
`44630f2`. `open_lra_port()` opens the MCU at 921600 baud without sending
commands; `send_frame()` and `stop_all()` implement the proven command framing.
`LraPulseSession` runs 150 ms pulses and explicit stops on a separate worker.
Enter it inside the serial-port context, call `trigger(channel)` for a pulse,
`stop()` to cancel pending/active pulses, and `check()` to surface write failures.
Session entry and exit stop all five channels. `fd=None` records frames for
offline simulation. Importing the module never opens a device.

The MCU port is separate from the XL330 motor bus. Sidebar triggers in
`tests/hardware/teleglove_bridge.py real2sim --lra-device /dev/ttyUSB1` control
LRA output only; the physical motors continue to supply feedback with torque off.
