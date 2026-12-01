#!/usr/bin/env python3
"""Latest five-finger CAD preview; --legacy selects the calibrated old model."""
import argparse
from pathlib import Path
import time
import mujoco
import mujoco.viewer

if __package__:
    from .reference_pose import REFERENCE_POSE as LEGACY_REFERENCE_POSE
    from .reference_pose import SCENE_PATH as LEGACY_SCENE_PATH
else:
    from reference_pose import REFERENCE_POSE as LEGACY_REFERENCE_POSE
    from reference_pose import SCENE_PATH as LEGACY_SCENE_PATH

LATEST_SCENE_PATH = Path(__file__).resolve().parent / 'latest' / 'scene.xml'
LATEST_REFERENCE_POSE = 'cad_reference'


def reset_pose(model, data, reference_pose):
    """Reset state and control targets to the selected model's own reference."""
    key_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, reference_pose)
    if key_id < 0:
        raise ValueError(f'Model is missing reference pose {reference_pose!r}.')
    mujoco.mj_resetDataKeyframe(model, data, key_id)
    mujoco.mj_forward(model, data)


def load_scene(*, legacy=False):
    """Load the default CAD preview, or explicitly select the calibrated model."""
    scene_path = LEGACY_SCENE_PATH if legacy else LATEST_SCENE_PATH
    reference_pose = LEGACY_REFERENCE_POSE if legacy else LATEST_REFERENCE_POSE
    model = mujoco.MjModel.from_xml_path(str(scene_path))
    data = mujoco.MjData(model)
    reset_pose(model, data, reference_pose)
    return model, data


def run(make_hook=None, *, legacy=False):
    """Run a preview; make_hook(model, data) may return an on_frame() callback.

    Hardware bridge callers must use run_legacy: the new CAD zero and limits
    are not compatible with the existing physical-servo calibration.
    """
    model, data = load_scene(legacy=legacy)
    reference_pose = LEGACY_REFERENCE_POSE if legacy else LATEST_REFERENCE_POSE
    on_frame = make_hook(model, data) if make_hook else None
    events = {'paused': False, 'reset': False}

    def key_callback(key):
        if key == 32:
            events['paused'] = not events['paused']
        elif key == 259:
            events['reset'] = True

    if legacy:
        print(f'Loaded legacy calibration model: {model.nu} controls; 8 closed revolute connections.')
        print('Starts with EF rods horizontal. Backspace: horizontal reset.')
    else:
        print(f'Loaded latest five-finger CAD: {model.nu} controls (4 finger motors + 3 thumb axes).')
        print('Four finger abduction axes are locked, matching the exported CAD configuration.')
        print('9 loop closures: 5 revolute connections + 4 motor-housing welds. Backspace: CAD-reference reset.')
        print('Simulation preview only: existing hardware calibration and haptic demo remain on the legacy model.')
    print('Space: pause/run. Shift+Tab: right sidebar. Use Control targets to preserve linkage motion.')
    print('Mass/inertia are not calibrated; gravity and contacts are disabled for mechanism preview.')

    with mujoco.viewer.launch_passive(model, data, key_callback=key_callback,
                                     show_left_ui=True, show_right_ui=True) as viewer:
        with viewer.lock():
            viewer.cam.lookat[:] = model.stat.center
            viewer.cam.distance = 1.05 * model.stat.extent
            viewer.cam.azimuth = model.vis.global_.azimuth
            viewer.cam.elevation = model.vis.global_.elevation
        while viewer.is_running():
            started = time.monotonic()
            viewer.sync()
            with viewer.lock():
                if events['reset']:
                    reset_pose(model, data, reference_pose)
                    events['reset'] = False
                if on_frame:
                    on_frame()
                if not events['paused']:
                    for _ in range(max(1, round((1 / 60) / model.opt.timestep))):
                        mujoco.mj_step(model, data)
            time.sleep(max(0, 1 / 60 - (time.monotonic() - started)))


def run_legacy(make_hook=None):
    """Keep the physical bridge tied to its existing EF-horizontal calibration."""
    return run(make_hook, legacy=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--legacy', action='store_true',
                        help='Preview the old four-finger model used by calibration and hardware demos.')
    args = parser.parse_args(argv)
    run(legacy=args.legacy)


if __name__ == '__main__':
    main()
