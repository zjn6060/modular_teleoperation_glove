#!/usr/bin/env python3
"""Preview 1–5 fingers in thumb, index, middle, ring, little order."""

import argparse
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

if __package__:
    from .view_controls import FingerControls
else:
    from view_controls import FingerControls
from simulation.teleglove.lra_sidebar import LraSidebar
from simulation.teleglove.model import FINGER_ORDER, model_spec, preview_spec


def run(make_hook=None, *, fingers=4, preview=False, status_text=None, lra=None, lra_channels=None):
    """Preview a thumb-first subset, or run the existing calibrated bridge."""
    use_preview = make_hook is None or preview
    if fingers != 4 and not use_preview:
        raise ValueError("The calibrated servo bridge supports only the four-finger model.")
    if lra is not None and not use_preview:
        raise ValueError("LRA sidebar controls require the thumb-first feedback preview.")
    spec = preview_spec(fingers, lra=lra is not None) if use_preview else model_spec(4)
    model, data = spec.load()
    followers = FingerControls(model, data) if use_preview else None
    on_frame = make_hook(model, data) if make_hook else None
    lra_sidebar = LraSidebar(model, lra, lra_channels) if lra is not None else None
    events = {"paused": False, "reset": False}

    def key_callback(key):
        if key == 32:
            events["paused"] = not events["paused"]
        elif key == 259:
            events["reset"] = True

    print(
        f"TeleGlove: {fingers} fingers, {model.nu} controls, "
        f"{model.neq // 2} closed revolute connections."
    )
    print("Space: pause/run. Backspace: reset. Shift+Tab: toggle right sidebar.")
    if not use_preview:
        print("Starts with EF rods horizontal. Each finger has abduction and servo-horn controls.")
    else:
        print("Visible fingers: " + ", ".join(FINGER_ORDER[:fingers]))
        if on_frame is not None:
            print("Motor feedback drives flexion; the sidebar controls the unsensed axes.")
            print("Backspace resets the model and captures a new physical reference pose.")
        else:
            print(
                "Within each finger, the last edited linkage slider drives; the other joints follow."
            )
        print(
            "thumb_base_pitch and thumb_carrier_yaw control the dual-axis base; "
            "thumb_H controls the fingertip saddle."
        )
    print("Approximate inertias; gravity and contacts disabled for mechanism preview.")
    if lra_sidebar:
        print("LRA sliders: move lra_<finger>_pulse to 1 for 150 ms; return to 0 to rearm.")
        print("lra_stop_all or Backspace stops all vibration. Motor torque stays OFF.")

    with mujoco.viewer.launch_passive(
        model, data, key_callback=key_callback, show_left_ui=True, show_right_ui=True
    ) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = model.stat.center
            viewer.cam.distance = 1.05 * model.stat.extent
            viewer.cam.azimuth = model.vis.global_.azimuth
            viewer.cam.elevation = model.vis.global_.elevation
        while viewer.is_running():
            started = time.monotonic()
            viewer.sync()
            with viewer.lock():
                if events["reset"]:
                    if lra_sidebar:
                        lra_sidebar.reset(data)
                    spec.reset(model, data)
                    if followers:
                        followers.reset(data)
                    if preview and on_frame is not None and hasattr(on_frame, "reset"):
                        on_frame.reset()
                    events["reset"] = False
                if followers:
                    followers.read_targets(data)
                if on_frame:
                    on_frame()
                    if followers:
                        # The feedback hook owns each default flexion target.
                        # Sidebar edits may still control unsensed lateral axes.
                        for finger, actuator in followers.defaults.items():
                            followers.drivers[finger] = actuator
                            followers.targets[actuator] = data.ctrl[actuator]
                if lra_sidebar:
                    lra_sidebar.update(data)
                if not events["paused"]:
                    for _ in range(max(1, round((1 / 60) / model.opt.timestep))):
                        if followers:
                            followers.apply_targets(data)
                        mujoco.mj_step(model, data)
                if followers:
                    followers.finish_frame(data)
            text = status_text() if status_text is not None else ""
            if lra_sidebar:
                text += "\n" + lra.status_text() + " | slider 1 = pulse, 0 = rearm"
            if text:
                viewer.set_texts((None, None, text, ""))
            time.sleep(max(0, 1 / 60 - (time.monotonic() - started)))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--fingers",
        type=int,
        choices=range(1, 6),
        default=4,
        help="Show the first N fingers: thumb, index, middle, ring, little (default: 4).",
    )
    args = parser.parse_args(argv)
    run(fingers=args.fingers)


if __name__ == "__main__":
    main()
