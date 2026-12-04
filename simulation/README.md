# Bumi MuJoCo 仿真

从部署仓根目录构建并安装 Python 依赖。仿真使用同一份 C++ 部署控制器、ONNX、YAML 和参考动作，Python 负责 MuJoCo 物理、手柄输入和画面。目录内自带 Bumi3 MJCF 和网格，运行时只需本仓库和安装好的依赖。

```bash
./build.sh
python -m pip install -r simulation/requirements-sim.txt
```

如已配置过 CMake，也可以单独构建仿真库。

```bash
cmake --build build --target bumi_policy_sim -j4
```

## 手柄控制

启动后默认读取 `/dev/input/js0`。也可以通过 `--joystick` 显式启用，或用 `--joystick-device` 选择其他设备。手柄尚未就绪时会等待连接，拔出后会清空摇杆和按键状态并尝试重连。关闭窗口或按 `Ctrl+C` 退出。

```bash
python simulation/sim2sim.py
python simulation/sim2sim.py --joystick --joystick-device /dev/input/js1
```

先按 `Start`（`+`）使能，再按 `LB + Back`（`LB + -`）站立。站稳后按 `LB + X` 进入 WALK，左摇杆前后控制速度，右摇杆左右控制转向。左摇杆按下可从 WALK 回到站立。仿真在首次进入 WALK 前临时支撑机身。

部署和仿真共用 PartyMimic 动作和策略配置。在 WALK 模式下单按 `B` 轮选动作，单按 `A` 轮选策略。按 `LB + Y` 请求用所选策略播放所选动作。前进和转向摇杆的输入绝对值都不超过 `0.10` 时立即起播。摇杆未回中时，WALK 以零速指令继续运行，此时可用 `A`、`B` 更新待播选择。播放期间按 `LB + X` 可停止动作并切回 WALK。播完也会自动回到 WALK。

默认顺序为 `walk`（行走）、`crouch`（下蹲）、`flip_chair`，然后回到 `walk`。 [动作列表](../policy/partymimic/motions/playlist.yaml)

运行 PartyMimic 仿真前，在 `policies` 列表中按切换顺序填写策略 ONNX 的相对路径。列表为空时可运行 WALK 仿真。 [策略配置](../policy/partymimic/config.yaml)

倾斜/跌倒保护只在 WALK 策略中启用；PartyMimic 播放期间不做绝对倾斜保护，以允许深蹲、跳跃等大幅度动作。

默认采用参考项目的 Xbox/AoLion 映射，`LB/X/Y/B/A/+/-` 的 Linux 按键编号为 `4/2/3/1/0/7/6`，左摇杆按下为 `9`。前进和转向分别采用反向的轴 `1` 和 `3`。用 `--joystick-debug` 查看物理编号，用 `--joystick-button-map` 覆盖按键映射（格式为 `逻辑编号=物理编号`）。逻辑编号 `2/5/6/7/8/9/10/11` 分别对应 `LB/X/Y/B/A/+/-/左摇杆按下`。

```bash
python simulation/sim2sim.py --joystick-debug
python simulation/sim2sim.py --joystick-yaw-axis 2 --joystick-yaw-sign 1 --joystick-button-map 11=9
```

## 自动回放与验证

`--no-joystick` 运行自动演示，依次进入站立、WALK 和 PartyMimic，播完参考动作后回到 WALK。`--verify` 会检查动作是否完整播放、退出混合是否结束和最终是否回到 WALK。只检查 WALK 时，可以指定范围为 `[-1, 1]` 的前进和转向输入。

```bash
python simulation/sim2sim.py --no-joystick
python simulation/sim2sim.py --no-joystick --headless --verify
python simulation/sim2sim.py --no-joystick --headless --mode walk --vx 0.8 --duration 5 --verify
```

使用非默认构建目录时，通过 `--library` 指定 `libbumi_policy_sim.so`。通过 `--xml` 指定采用同名关节、执行器和 2 ms 步长的 Bumi MJCF。仿真库仅连接模拟传感器和执行器。

机器人模型来自 PartyMimic 的 `assets/bumi3_4340`，仿真版本加入地面和按训练配置设置的执行器力矩限制。 [模型来源许可证](robot/LICENSE)
