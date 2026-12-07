#!/usr/bin/env python3
"""Visualize DOGlove with 21 joint sliders; no hardware connection."""

import argparse
import sys
import time
from pathlib import Path

import mujoco.viewer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from simulation.doglove import apply_controls, load_model, reset_pose


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--scene", action="store_true", help="Show the upstream teleoperation scene variant."
    )
    args = parser.parse_args(argv)
    model, data = load_model(scene=args.scene)
    events = {"paused": False, "reset": False}

    def key_callback(key):
        if key == 32:
            events["paused"] = not events["paused"]
        elif key == 259:
            events["reset"] = True

    print(f"DOGlove: {model.nu} joint controls. Expand Control in the right sidebar.")
    print("Space: pause/resume. Backspace: reset. Shift+Tab: toggle right sidebar.")
    print("Kinematic visualization: sliders set joint poses directly; no hardware connection.")
    with mujoco.viewer.launch_passive(
        model, data, key_callback=key_callback, show_left_ui=True, show_right_ui=True
    ) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = model.stat.center
            viewer.cam.distance = 1.5 * model.stat.extent
            viewer.cam.azimuth = model.vis.global_.azimuth
            viewer.cam.elevation = model.vis.global_.elevation
        while viewer.is_running():
            started = time.monotonic()
            viewer.sync()
            with viewer.lock():
                if events["reset"]:
                    reset_pose(model, data)
                    events["reset"] = False
                if not events["paused"]:
                    apply_controls(model, data)
            time.sleep(max(0, 1 / 60 - (time.monotonic() - started)))


if __name__ == "__main__":
    main()
