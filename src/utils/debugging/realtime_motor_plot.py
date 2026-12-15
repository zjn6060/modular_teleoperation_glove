"""Real-time visualization for multi-motor telemetry."""

from __future__ import annotations

import math
import time
from collections import deque
from collections.abc import Iterable, Mapping

from xl330 import MotorConfig, MotorTelemetry


class RealtimeMotorPlot:
    """Show motor panes in one figure, with up to three panes per row."""

    def __init__(
        self,
        motors: Iterable[MotorConfig],
        *,
        window_seconds: float = 20.0,
        title: str = "XL330 real-time state feedback",
    ) -> None:
        if not math.isfinite(window_seconds) or window_seconds <= 0:
            raise ValueError("window_seconds must be finite and positive.")
        motor_list = tuple(motors)
        if not motor_list:
            raise ValueError("At least one motor is required.")

        import matplotlib.pyplot as plt

        ids = [motor.motor_id for motor in motor_list]
        if len(ids) != len(set(ids)):
            raise ValueError("Telemetry plot motor IDs must be unique.")
        self._plt = plt
        self.motors = motor_list
        self.window_seconds = float(window_seconds)
        self._started = time.monotonic()
        self._closed = False
        self._history = {
            motor.motor_id: {key: deque() for key in ("time", "position", "velocity", "torque")}
            for motor in motor_list
        }
        self._panels = {}
        columns = min(3, len(motor_list))
        rows = math.ceil(len(motor_list) / columns)
        self.figure = plt.figure(figsize=(6 * columns, 9 * rows), layout="constrained")
        self.figure.canvas.manager.set_window_title(title)
        self.figure.suptitle(title, fontsize=16)
        self.figure.canvas.mpl_connect("close_event", self._on_close)
        grid = self.figure.add_gridspec(4 * rows, columns, height_ratios=[1, 1, 1, 0.65] * rows)
        time_axis = None

        for index, motor in enumerate(motor_list):
            row, column = divmod(index, columns)
            axes = []
            for offset in range(3):
                axis = self.figure.add_subplot(grid[4 * row + offset, column], sharex=time_axis)
                if time_axis is None:
                    time_axis = axis
                axes.append(axis)
            status_axis = self.figure.add_subplot(grid[4 * row + 3, column])
            status_axis.set_axis_off()
            motor_title = f"{motor.name or 'Motor'} (ID {motor.motor_id})"

            position_axis, velocity_axis, torque_axis = axes
            position_axis.set_title(motor_title, fontsize=14, fontweight="bold", pad=12)
            (position_line,) = position_axis.plot([], [], color="tab:blue", linewidth=1.5)
            (velocity_line,) = velocity_axis.plot([], [], color="tab:orange", linewidth=1.5)
            (torque_line,) = torque_axis.plot([], [], color="tab:purple", linewidth=1.5)

            position_axis.set_ylabel("position [deg]")
            velocity_axis.set_ylabel("velocity [rpm]")
            torque_axis.set_ylabel("torque est. [mN·m]")
            torque_axis.set_xlabel("time [s]")
            position_axis.tick_params(labelbottom=False)
            velocity_axis.tick_params(labelbottom=False)
            for axis in axes:
                axis.grid(True, alpha=0.3)
                axis.tick_params(labelsize=10)

            status = status_axis.text(
                0.01,
                0.97,
                "waiting for data",
                transform=status_axis.transAxes,
                ha="left",
                va="top",
                fontsize=10,
                linespacing=1.6,
                bbox={"boxstyle": "round", "facecolor": "white", "alpha": 0.82},
            )
            self._panels[motor.motor_id] = {
                "axes": axes,
                "position_line": position_line,
                "velocity_line": velocity_line,
                "torque_line": torque_line,
                "status": status,
            }

        self._time_axis = time_axis
        plt.show(block=False)

    def _on_close(self, _event) -> None:
        self._closed = True

    def __enter__(self) -> RealtimeMotorPlot:
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()

    @property
    def is_open(self) -> bool:
        return not self._closed and self._plt.fignum_exists(self.figure.number)

    def update(
        self,
        telemetry: Mapping[int, MotorTelemetry],
        *,
        timestamp: float | None = None,
    ) -> None:
        if not self.is_open:
            return
        elapsed = (time.monotonic() if timestamp is None else timestamp) - self._started
        cutoff = elapsed - self.window_seconds

        for motor in self.motors:
            motor_id = motor.motor_id
            sample = telemetry.get(motor_id)
            if sample is None:
                continue

            history = self._history[motor_id]
            values = {
                "time": elapsed,
                "position": math.degrees(sample.position_rad),
                "velocity": sample.velocity_rpm,
                "torque": (
                    sample.estimated_torque_nm * 1000.0
                    if sample.estimated_torque_nm is not None
                    else math.nan
                ),
            }
            for key, value in values.items():
                history[key].append(value)
            while history["time"] and history["time"][0] < cutoff:
                for series in history.values():
                    series.popleft()

            panel = self._panels[motor_id]
            times = history["time"]
            panel["position_line"].set_data(times, history["position"])
            panel["velocity_line"].set_data(times, history["velocity"])
            panel["torque_line"].set_data(times, history["torque"])
            torque_text = (
                f"{sample.estimated_torque_nm * 1000.0:+.1f} mN·m"
                if sample.estimated_torque_nm is not None
                else "n/a"
            )
            panel["status"].set_text(
                f"current {sample.current_ma:+.0f} mA  "
                f"PWM {sample.pwm_percent:+.1f}%\n"
                f"voltage {sample.input_voltage_v:.1f} V  "
                f"temperature {sample.temperature_c:.0f} °C\n"
                f"torque {'ON' if sample.torque_enabled else 'OFF'}  "
                f"moving {'yes' if sample.moving else 'no'}  "
                f"HW error {sample.hardware_error:#04x}\n"
                f"estimated torque {torque_text}"
            )
            panel["status"].set_color("darkred" if sample.hardware_error else "black")
            for axis in panel["axes"]:
                axis.relim()
                axis.autoscale_view(scalex=False, scaley=True)
        self._time_axis.set_xlim(
            max(0.0, elapsed - self.window_seconds),
            max(self.window_seconds, elapsed),
        )
        self.figure.canvas.draw_idle()
        self.figure.canvas.flush_events()
        self._plt.pause(0.001)

    def close(self) -> None:
        self._closed = True
        if self._plt.fignum_exists(self.figure.number):
            self._plt.close(self.figure)
