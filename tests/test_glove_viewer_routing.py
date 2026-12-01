"""Keep latest CAD preview routing separate from existing hardware calibration."""
from pathlib import Path

import mujoco
import numpy as np
import pytest

from simulation.glove import reference_pose, servo_bridge, view_glove
from driver.errors import SafetyError


def test_default_and_legacy_load_paths_are_explicit(monkeypatch):
    paths = []
    resets = []
    model = object()
    data = object()
    monkeypatch.setattr(view_glove.mujoco, 'MjModel', type('ModelLoader', (), {
        'from_xml_path': staticmethod(lambda path: paths.append(Path(path)) or model),
    }))
    monkeypatch.setattr(view_glove.mujoco, 'MjData', lambda loaded: data)
    monkeypatch.setattr(view_glove, 'reset_pose', lambda *args: resets.append(args))

    assert view_glove.load_scene() == (model, data)
    assert paths[-1] == view_glove.LATEST_SCENE_PATH
    assert paths[-1].parts[-3:] == ('glove', 'latest', 'scene.xml')
    assert resets[-1] == (model, data, 'cad_reference')

    assert view_glove.load_scene(legacy=True) == (model, data)
    assert paths[-1] == reference_pose.SCENE_PATH
    assert paths[-1].parts[-2:] == ('glove', 'scene.xml')
    assert resets[-1] == (model, data, 'ef_horizontal')


def test_cli_default_and_legacy_selection(monkeypatch):
    selections = []
    monkeypatch.setattr(view_glove, 'run', lambda **kwargs: selections.append(kwargs))
    view_glove.main([])
    view_glove.main(['--legacy'])
    assert selections == [{'legacy': False}, {'legacy': True}]


def test_bridge_is_pinned_to_legacy_wrapper(monkeypatch):
    assert servo_bridge.run is view_glove.run_legacy
    seen = []
    hook = object()
    monkeypatch.setattr(view_glove, 'run', lambda *args, **kwargs: seen.append((args, kwargs)))
    servo_bridge.run(hook)
    assert seen == [((hook,), {'legacy': True})]


def test_reference_reset_restores_state_and_controls():
    model = mujoco.MjModel.from_xml_string('''
        <mujoco>
          <worldbody><body><joint name="test"/><geom type="sphere" size="0.01"/></body></worldbody>
          <actuator><position joint="test"/></actuator>
          <keyframe><key name="cad_reference" qpos="0.2" ctrl="0.3"/></keyframe>
        </mujoco>
    ''')
    data = mujoco.MjData(model)
    data.qpos[:] = -0.5
    data.qvel[:] = 1.0
    data.ctrl[:] = 0.9
    view_glove.reset_pose(model, data, 'cad_reference')
    np.testing.assert_array_equal(data.qpos, [0.2])
    np.testing.assert_array_equal(data.qvel, [0.0])
    np.testing.assert_array_equal(data.ctrl, [0.3])
    with pytest.raises(ValueError, match='missing reference pose'):
        view_glove.reset_pose(model, data, 'ef_horizontal')


@pytest.mark.parametrize('mode', ['real2sim', 'sim2real'])
@pytest.mark.parametrize('key_name', ['cad_reference', 'ef_horizontal'])
def test_bridge_rejects_new_geometry_before_any_driver_access(mode, key_name):
    # Even matching motor names (or renaming a key) cannot reuse the old offsets.
    names = ('index_motor', 'middle_motor', 'ring_motor', 'little_motor')
    bodies = ''.join(
        f'<body name="new_{name}"><joint name="{name}"/>'
        '<geom type="sphere" size="0.01"/></body>' for name in names
    )
    actuators = ''.join(f'<position name="{name}" joint="{name}"/>' for name in names)
    model = mujoco.MjModel.from_xml_string(
        f'<mujoco><worldbody>{bodies}</worldbody><actuator>{actuators}</actuator>'
        f'<keyframe><key name="{key_name}"/></keyframe></mujoco>'
    )
    data = mujoco.MjData(model)

    class NoHardwareAccess:
        def __getattr__(self, name):
            pytest.fail(f'Rejected model must not access the driver: {name}')

    hook = servo_bridge.make_bridge(NoHardwareAccess(), {'servos': []}, [], mode)
    with pytest.raises(SafetyError, match='latest model requires new calibration'):
        hook(model, data)
