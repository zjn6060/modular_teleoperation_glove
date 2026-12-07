# DOGlove model assets

Downloaded from [zjn6060/DOGlove](https://github.com/zjn6060/DOGlove), branch
`dev_chi`, commit `d0cf30d11335c3571e8b9877354c05854531f7b1`, matching the former
reference entry. The original project is [TEA-Lab/DOGlove](https://github.com/TEA-Lab/DOGlove).

All STL meshes have one copy under `meshes/`. The MJCF files use that mesh
directory; the URDF uses relative mesh paths and the same MuJoCo mesh directory.
Joint definitions, geometry, and control parameters are preserved. Source hashes
and local layout changes are recorded in `provenance.json`; licensing is preserved
in `LICENSE.DOGlove`.

From the repository root:

```bash
conda activate teleglove_deployment
python tests/simulation/view_doglove.py
```

The viewer exposes all 21 joint controls in the right **Control** sidebar.
Sliders set poses directly without running dynamics or connecting hardware. Space
pauses/resumes pose updates, Backspace resets, and Shift+Tab toggles the right panel.
Add `--scene` to preview the upstream scene variant.

`DOGlove-v3-teleop-scene.xml` provides the upstream scene variant, and
`DOGlove_Ver20241223.urdf` provides the upstream URDF representation. These are
reference model assets; the TeleGlove hardware bridge still uses its calibrated
four-finger model under `asset/teleglove/four_finger/`.
