> 四指连杆保留原本地版本；2026-12-15 更新手掌与双轴拇指，并给所有手指添加指端振动支架预览。
> The calibrated four-finger bridge is in `../../../tests/hardware/`; the haptic demo is in `../../../tests/simulation/`. Reusable helpers are in `../../../src/simulation/teleglove/`.

# TeleGlove 五指 MuJoCo 模型

手掌与拇指来源：Onshape「01 Full Glove - 双轴拇指 + 参数化四指」，工作区 `3ca4261347feefa38525a65a`，导出于 2026-12-15。接入新版掌板、双轴拇指、AD01/AD02/AD03 及指端附件；四指原连杆机构、网格、坐标、控制与约束不变。来源与坐标转换见 `thumb_update_20261215.json`。

## Fingertip vibration holders

All five fingers now include the blue fingertip carrier and pale LRA holder,
reusing `thumb_v2_DOGlove_Thumb_distal_M3.stl` and
`thumb_v2_DOGlove_lra_holder.stl`. The four older fingers use fixed visual
attachments at their FGH end-pivot holes, aligned with the terminal linkage.
They follow that linkage without adding joints or sliders. Their geometry has
zero density so the existing linkage mass and inertia stay unchanged.

The thumb holder's imported offset left a visible gap; its preview placement
now seats against the carrier, using the same spacing as the four added holders.
These are local preview placements, not a new CAD export or validated mounting
dimensions. The source meshes are unchanged. No vibration physics or hardware
commands are added. Selecting fewer fingers also removes their attachments.

## 打开带侧栏的 viewer

在仓库根目录激活环境后运行：

```bash
conda activate teleglove_deployment
python tests/simulation/view_teleglove.py --fingers 5
```

`--fingers` 接受 1–5，始终按拇指、食指、中指、无名指、小指截取前 N 指。
例如 `--fingers 3` 只显示拇指、食指、中指；控制滑块也按此顺序分组。
未选择的手指及其关节、执行器和闭环约束在内存中移除，不改写原始模型文件。

viewer 和主循环位于 `tests/simulation/view_teleglove.py --fingers 5`；可复用联动助手位于 `src/simulation/teleglove/`。本文件夹只保存模型、网格和导出记录。

两侧面板默认显示。在右侧展开 **Control**，拖动滑块控制。**Shift+Tab** 显示或隐藏右侧面板，**空格**暂停或继续，**Backspace**恢复初始姿态。

- 四指沿用原控制名称。
- `thumb_base_pitch`、`thumb_carrier_yaw`：拇指底座双轴，独立控制。
- `thumb_A`：拇指连杆的默认驱动。
- `thumb_C/D`：其他连杆控制；同一根手指中最后修改的连杆滑块负责驱动，其余连杆随动。
- `thumb_H`：拇指指端鞍座，独立控制。

30 个滑块对应仿真关节，并不表示 30 台实体电机。此 viewer 不连接真实电机。

## 模型内容与验证

`scene.xml` 为入口，包含 `robot.xml`，必须与 `assets/` 网格一起保留。模型有 30 个树形关节，以及用 18 个连接约束表示的 9 处闭环转动连接。新版 STL 使用 `thumb_v2_` 前缀；旧网格保留但不再由新版拇指/掌板引用。

`validation.json`、`onshape_validation.json` 和 `export_manifest.json` 记录的是旧版装配，不代表当前掌板与拇指版本。

`repair_notes.json` 和 `validation_follow.json` 保留此前四指版本的记录。

`config.json` 记录源装配。当前 XML 已处理闭环和刚性分组，直接运行 onshape-to-robot 会覆盖这些处理；更新模型时应先另行导出并核验闭环，再替换当前文件。

目前用于机构预览：质量和惯量为估算值，关闭重力和碰撞。滑块范围为预览范围，尚未标定实际机械限位；用于动力学或 sim2real 前需进一步标定。

![五指手套机构预览](preview.png)
