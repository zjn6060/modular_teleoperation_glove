"""Check thumb-first preview subsets, linkage controls, and CLI selection."""

import mujoco
import numpy as np
import pytest

from simulation.teleglove.model import preview_spec
from tests.simulation import view_teleglove
from tests.simulation.view_controls import FingerControls, control_groups

ORDER = ("thumb", "index", "middle", "ring", "little")
CONTROLS = (
    ("thumb_base_pitch", "thumb_carrier_yaw", "thumb_A", "thumb_C", "thumb_D", "thumb_H"),
    ("index_mcp_abduction", "j2", "j3", "j5", "j6", "j7"),
    ("middle_mcp_abduction", "j10", "j12", "j13", "j14", "j15"),
    ("ring_mcp_abduction", "j26", "j28", "j29", "j30", "j31"),
    ("little_mcp_abduction", "j18", "j20", "j21", "j22", "j24"),
)


@pytest.mark.parametrize("count", range(1, 6))
def test_preview_contains_only_selected_fingers_and_ordered_controls(count):
    model, data = preview_spec(count).load()
    assert [model.actuator(i).name for i in range(model.nu)] == [
        name for controls in CONTROLS[:count] for name in controls
    ]
    for finger in ORDER[:count]:
        assert model.body(f"link_{finger}_mcp_abduction").id > 0
    for finger in ORDER[count:]:
        with pytest.raises(KeyError):
            model.body(f"link_{finger}_mcp_abduction")
    assert model.neq == 4 * count - 2
    assert model.njnt == model.nu == 6 * count
    assert list(FingerControls(model, data).defaults) == list(ORDER[:count])


@pytest.mark.parametrize("count", range(1, 6))
def test_subset_linkages_follow_selected_slider_and_reset(count):
    spec = preview_spec(count)
    model, data = spec.load()
    controls = FingerControls(model, data)
    original = data.qpos.copy()
    original_ctrl = data.ctrl.copy()
    # Switch from the default driver to another linkage slider in every finger.
    sliders = ["thumb_C"] + [names[2] for names in CONTROLS[1:count]]
    for slider in sliders:
        data.ctrl[model.actuator(slider).id] += 0.03
    controls.read_targets(data)
    assert list(controls.drivers.values()) == [model.actuator(slider).id for slider in sliders]
    for _ in range(500):
        controls.apply_targets(data)
        mujoco.mj_step(model, data)
    controls.finish_frame(data)
    controls.read_targets(data)
    assert np.all(np.isfinite(data.qpos))
    assert not np.allclose(data.qpos, original)
    assert not any(w.number for w in data.warning)
    assert max(abs(data.efc_pos[: model.neq * 3])) < 0.001
    spec.reset(model, data)
    controls.reset(data)
    np.testing.assert_array_equal(data.qpos, original)
    np.testing.assert_array_equal(data.ctrl, original_ctrl)


@pytest.mark.parametrize("count", [0, -1, 6, 1.5, True])
def test_invalid_finger_count_is_rejected(count):
    with pytest.raises(ValueError, match="1 to 5"):
        preview_spec(count)


@pytest.mark.parametrize("count", range(1, 6))
def test_cli_accepts_every_count(monkeypatch, count):
    selected = []
    monkeypatch.setattr(view_teleglove, "run", lambda **kwargs: selected.append(kwargs))
    view_teleglove.main(["--fingers", str(count)])
    assert selected == [{"fingers": count}]


@pytest.mark.parametrize("count", ["0", "6"])
def test_cli_rejects_out_of_range_counts(count):
    with pytest.raises(SystemExit) as exc:
        view_teleglove.main(["--fingers", count])
    assert exc.value.code == 2


def test_incomplete_finger_control_group_is_rejected():
    with pytest.raises(ValueError):
        control_groups(["thumb_mcp_abduction", "thumb_A"])


@pytest.mark.parametrize("count", range(1, 6))
def test_each_selected_finger_has_a_rigidly_attached_vibration_holder(count):
    model, data = preview_spec(count).load()
    holder_mesh = model.mesh("thumb_v2_DOGlove_lra_holder").id
    assert np.count_nonzero(model.geom_dataid == holder_mesh) == count
    tips = {
        "thumb": "thumb_v2_doglove_thumb_distal_m3",
        "index": "link_j7",
        "middle": "link_j15",
        "ring": "link_j31",
        "little": "link_j24",
    }
    for finger in ORDER[:count]:
        tip = model.body(tips[finger]).id
        holder = model.body(
            "thumb_v2_doglove_lra_holder_2" if finger == "thumb" else f"{finger}_lra_holder"
        ).id
        assert model.body_jntnum[holder] == 0
        relative = (data.xpos[holder] - data.xpos[tip]) @ data.xmat[tip].reshape(3, 3)
        old_position = data.xpos[holder].copy()
        # Moving the terminal linkage must carry the holder with it.
        joint = model.body_jntadr[tip]
        data.qpos[model.jnt_qposadr[joint]] += 0.2
        mujoco.mj_forward(model, data)
        assert not np.allclose(data.xpos[holder], old_position)
        new_relative = (data.xpos[holder] - data.xpos[tip]) @ data.xmat[tip].reshape(3, 3)
        np.testing.assert_allclose(new_relative, relative, atol=1e-12)
    for finger in ORDER[count:]:
        with pytest.raises(KeyError):
            model.body(f"{finger}_lra_holder")
