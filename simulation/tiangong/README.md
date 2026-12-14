# 天宫右手三球接触与 DOGlove 振动测试

MuJoCo 场景在天宫无腿模型的右手活动范围内放置三个固定球体，直径从上到下为 5 cm、10 cm 和 15 cm。模型和网格来自 [DOGlove 的天宫资产目录](https://github.com/zjn6060/DOGlove/tree/dev_chi/assets/tg2_inspirehand)，将 `--robot-model` 指向本机的 `tg2_inspirehand.xml`，并保留它旁边的 `meshes/` 目录。

从本仓库根目录运行。省略 `--port` 可纯仿真预览。连接 DOGlove 主板时传入它实际使用的串口。

```bash
conda activate myglove
python -m simulation.tiangong.contact_lra \
  --robot-model "$HOME/DOGlove/assets/tg2_inspirehand/tg2_inspirehand.xml" \
  --port /dev/ttyUSB0
```

使用右侧 **Control** 改变右臂关节目标。起始姿态下，把 `shoulder_roll_r_joint` 从 `-0.42` 调到 `-0.30` rad 可以碰到中间的球。**Backspace** 回起始姿态，**Space** 暂停或继续。视窗显示接触点和接触力箭头。

球体与手指的接触力达到 0.05 N 时触发约 150 ms 的点振。相同手指与球体的连续接触只触发一次，离开约 65 ms 后重新接触可再触发。默认通道从拇指到小指为 0、1、2、3、4，掌心借用中指通道。接线顺序不同时用 `--channels` 指定五个通道。

DOGlove 固件会重复播放当前波形，直到收到停止指令。程序在每次点振后显式停止该通道，并在关闭视窗时停止全部通道。主板若在断开串口后仍有输出，关掉主板电源。

关闭视窗后，可用以下命令测试五路振动，或加 `--stop` 仅发送停止指令。

```bash
python -m simulation.tiangong.lra_test /dev/ttyUSB0
python -m simulation.tiangong.lra_test --stop /dev/ttyUSB0
```
