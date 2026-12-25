# 天宫右手三球接触与 DOGlove 振动测试

MuJoCo 场景在天宫无腿模型的右手活动范围内放置三个固定球体，直径从上到下为 5 cm、10 cm 和 15 cm。将 `--robot-model` 指向 `tg2_inspirehand.xml`，并保留它旁边的 `meshes/` 目录。验证用的 DOGlove 模型来自提交 `d0cf30d`。[DOGlove 天宫资产](https://github.com/zjn6060/DOGlove/tree/d0cf30d11335c3571e8b9877354c05854531f7b1/assets/tg2_inspirehand)

## 在新电脑上配置

在装有 Git 和 Miniconda 的 Linux 电脑上，将两个仓库克隆到同一个父目录。环境清单会安装 Python 3.11、MuJoCo 3.5.0 和舵机测试所需的 DYNAMIXEL SDK。

```bash
git clone -b glove-servo-bridge https://github.com/zjn6060/modular_teleoperation_glove.git
git clone -b dev_chi https://github.com/zjn6060/DOGlove.git
cd modular_teleoperation_glove
conda env create -f environment.yml
conda activate myglove
python -m pytest -q driver/tests tests
```

从仓库根目录启动仿真。

```bash
python -m simulation.tiangong.contact_lra \
  --robot-model ../DOGlove/assets/tg2_inspirehand/tg2_inspirehand.xml
```

接上 DOGlove 后，用 `python -m serial.tools.list_ports -v` 查看主板串口，并在启动命令末尾追加 `--port` 和实际设备路径，例如 `--port /dev/ttyUSB0`。舵机测试使用舵机适配器的实际端口，默认值可在 `config/servos.json` 中调整。

使用右侧 **Control** 改变右臂关节目标。起始姿态下，把 `shoulder_roll_r_joint` 从 `-0.42` 调到 `-0.30` rad 可以碰到中间的球。**Backspace** 回起始姿态，**Space** 暂停或继续。视窗显示接触点和接触力箭头。

球体与手指的接触力达到 0.05 N 时触发约 150 ms 的点振。相同手指与球体的连续接触只触发一次，离开约 65 ms 后重新接触可再触发。默认通道从拇指到小指为 0、1、2、3、4，掌心借用中指通道。接线顺序不同时用 `--channels` 指定五个通道。

DOGlove 固件会重复播放当前波形，直到收到停止指令。程序在每次点振后显式停止该通道，并在关闭视窗时停止全部通道。主板若在断开串口后仍有输出，关掉主板电源。

关闭视窗后，可用以下命令测试五路振动，或加 `--stop` 仅发送停止指令。

```bash
python -m simulation.tiangong.lra_test /dev/ttyUSB0
python -m simulation.tiangong.lra_test --stop /dev/ttyUSB0
```
