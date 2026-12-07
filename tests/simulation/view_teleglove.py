#!/usr/bin/env python3
"""Interactive TeleGlove mechanism preview: select four or five fingers."""

import argparse
import sys
import time
from pathlib import Path

import mujoco
import mujoco.viewer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))

if __package__:
    from .view_controls import FiveFingerControls
else:
    from view_controls import FiveFingerControls
from simulation.teleglove.model import model_spec


def run(make_hook=None, *, fingers=4):
    """Run either preview; make_hook(model, data) supports the four-finger bridge."""
    spec = model_spec(fingers)
    if fingers != 4 and make_hook is not None:
        raise ValueError("The calibrated servo bridge supports only the four-finger model.")
    model, data = spec.load()
    followers = FiveFingerControls(model, data) if fingers == 5 else None
    on_frame = make_hook(model, data) if make_hook else None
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
    if fingers == 4:
        print("Starts with EF rods horizontal. Each finger has abduction and servo-horn controls.")
    else:
        print("Within each finger, the last edited linkage slider drives; the other joints follow.")
        print("thumb_mcp_abduction controls the palm hinge; thumb_H controls the fingertip saddle.")
    print("Approximate inertias; gravity and contacts disabled for mechanism preview.")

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
                    spec.reset(model, data)
                    if followers:
                        followers.reset(data)
                    events["reset"] = False
                if followers:
                    followers.read_targets(data)
                if on_frame:
                    on_frame()
                if not events["paused"]:
                    for _ in range(max(1, round((1 / 60) / model.opt.timestep))):
                        if followers:
                            followers.apply_targets(data)
                        mujoco.mj_step(model, data)
                if followers:
                    followers.finish_frame(data)
            time.sleep(max(0, 1 / 60 - (time.monotonic() - started)))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--fingers",
        type=int,
        choices=(4, 5),
        default=4,
        help="Model version to visualize (default: 4).",
    )
    args = parser.parse_args(argv)
    run(fingers=args.fingers)


if __name__ == "__main__":
    main()
