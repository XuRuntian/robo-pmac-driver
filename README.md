# robo-pmac-driver

五轴连续体机器人的 Python 上位机：Omega / LeRobot → ZMQ → 坐标映射与滤波 → DLS IK → 拉索/电机映射 → PMAC PVT。

## 可选的形状反馈

[方案 A 的位置和工具轴反馈](docs/pose_feedback.md) 默认关闭。加 `--shape-feedback observe` 可以对照位置和倾斜修正，保留原有 IK 目标。仅使用本机 v2 在线形状消息，拒绝回放。主动补偿目前只做过离线和模拟验证。

## 当前真机遥操作基线

以下是用户确认可用的流程，命令在 **Git Bash** 中运行。driver 使用本仓库虚拟环境，LeRobot 使用自己的虚拟环境。实际映射和参数以 `config/robot_interface.yaml`、`config/omega_teleop.yaml`、`config/continuum.yaml` 为准。

当前 Omega 遥操作使用 `config/continuum.yaml` 中的 `actuation.phi_c_offset_deg: 0`。实测设为 180° 时，远端 C 段的局部弯曲方向与操作者预期相反。保持现有启动命令，分段方向记录见 [C 段安装角验证](#c-段安装角验证)。

### 终端 1：driver

```bash
cd /d/project/surgical_continuum_robot/robo-pmac-driver

./.venv/Scripts/python.exe apps/continuum_driver_server.py \
  --execute \
  --interface-config config/robot_interface.yaml \
  --wait-mode windows-highres \
  --live-debug \
  --latency-csv "outputs/teleop_parallel_$(date +%Y%m%d_%H%M%S).csv"
```

`--latency-csv` 可省略；去掉 `--execute` 为 dry-run。硬件通信使用配套 `surgical_continuum_robot_pmac` 工程的协议 v2。

driver 默认在每个 PVT 控制周期提交后读取一次五轴编码器快照，当前目标为 50 Hz。可加 `--feedback-hz 10` 降低读取频率。读取和控制共用通信链路，实际频率取决于周期耗时。采集时可通过 5556 状态消息的 `status` 或 CSV 中的 `feedback_new` 和 `feedback_sequence` 区分新样本与复用样本。`feedback_start_ns`、`feedback_end_ns` 是主机 `perf_counter_ns()` 记录的读取起止时间。dry-run 下没有真实反馈，序号为 0。

### 终端 2：LeRobot / Omega

```bash
cd /d/project/surgical_continuum_robot/robo-pmac-driver

/d/project/lerobot/.venv/Scripts/python.exe \
  -m lerobot.scripts.lerobot_teleoperate \
  --robot.type=continuum_pmac \
  --robot.id=continuum_robot \
  --robot.remote_ip=127.0.0.1 \
  --teleop.type=omega_continuum \
  --teleop.id=omega_master \
  --teleop.omega_config=D:/project/surgical_continuum_robot/robo-pmac-driver/config/omega_teleop.yaml \
  --teleop.raw_pose_endpoint=tcp://127.0.0.1:5558
```

5558 广播供可选的独立仿真使用，无订阅者也可正常遥操作。仿真启动方式见 [并行仿真与复位](docs/parallel_teleop.md)。

### 可选终端 3：同步采集 WiserScope 与五轴反馈

录制时在上面终端 1 的 driver 命令中加 `--acquisition-port 5559`，保留默认每周期反馈。终端 2 不变。单独的本机 PUB 广播不占用 LeRobot 的 5556 状态通道。先关闭其他 WiserScope 录制程序。

```bash
cd /d/project/surgical_continuum_robot/continuum-data-acquisition
/d/project/lerobot/.venv/Scripts/python.exe record.py
```

看到 READY 后按 **F8** 开始，**F9** 保存一段，**F10** 保存、退出采集并导出本地 LeRobot 数据集。热键不控制机器人。默认保存到 `D:/project/lerobot_data/continuum/`。完整字段、对齐规则和离线验证见同级仓库 `continuum-data-acquisition/README.md`。采集程序拒绝把 dry-run 当成真实反馈。

### 复位

- 自动伸直：先停止终端 2 的 LeRobot，保持 driver 运行，按 **H**。两段弯曲归零，进给保持。
- **R**：清除指令偏移并重新建立参考，不命令电机运动。
- 手动电机复位：先退出 LeRobot 和 driver，再单独运行下面的工具。PMAC 连接不能由两个控制进程同时持有。

```bash
cd /d/project/surgical_continuum_robot/robo-pmac-driver
./.venv/Scripts/python.exe apps/keyboard_reset_motor.py --execute
```

按键与复位细节见 [并行仿真与复位](docs/parallel_teleop.md)。未采用的工作空间标定 UI、命令行工具及其 driver 加载功能已移除；当前基线不需要额外标定文件。

## 键盘分别控制近端和远端弯曲

在 Git Bash 中运行。默认 dry-run，不连接 PMAC。以下示例将近端 A 和远端 C 的正向都设为 90°，反向就是 −90°。

```bash
./.venv/Scripts/python.exe apps/keyboard_continuum_joint.py --phi-a-deg 90 --phi-c-deg 90
```

| 全局按键 | 操作 |
| --- | --- |
| Q / W | 近端 A 弯曲角减小 / 增大 |
| A / S | 远端 C 弯曲角减小 / 增大 |
| Shift | 慢速微调，默认 4°/s，和 Ctrl 同按时慢速优先 |
| Ctrl | 快速调节，默认 40°/s |
| Space | 按住冻结目标，松开后仍按着的方向键会继续生效 |
| H | 按住使两段逐渐回到启动参考，松开即保持 |
| Esc | 退出，不自动回到启动参考 |

两段可同时控制，松开方向键保持当前目标。每段默认弯曲指令速度为 20°/s，可用 `--bend-deg-per-s` 修改。Shift 和 Ctrl 倍率分别由 `--fine-scale`（默认 0.2）和 `--coarse-scale`（默认 2）指定。速度数值和倍率沿用电机复位脚本的默认值，这里控制的是每段的弯曲角，电机转速由拉索模型换算。按键在其他窗口也生效，操作期间避免使用 Ctrl+S 等应用快捷键。

弯曲角跨过零点后沿预设方向的反向继续弯曲。例如近端设为 90° 时，按 W 到 +10°，再按住 Q 可经 0° 到 −10°。将两个方向角都设成 0° 可试另一个平面（0° / 180°），也可分别指定。方向角使用各段局部坐标。

**两段默认均不限制弯曲指令角。** 按住方向键会持续累加指令，超过模型角度范围时终端只显示警告。可选用 `--max-theta-a-deg` 和 `--max-theta-c-deg` 分别设置对称限幅，设为 0 可锁定该段的弯曲指令。终端显示相对启动姿态的指令角，无法测量真实弯曲角。进给保持启动位置。近端运动时程序会按拉索模型补偿远端电机。

真机测试前先退出 LeRobot、driver 和其他 PMAC 控制程序。核对 dry-run 输出的物理轴序 `[2,1,3,4,5]`、符号 `[+,-,-,-,+]` 和实际起始姿态后，再给同一命令加 `--execute`。脚本把启动时的编码器读数作为零点。指令限幅不代表已验证的机械行程。

### C 段安装角验证

键盘关节测试和遥操作 driver 启动时都读取 `config/continuum.yaml`。配置值为度，内部使用弧度。正向换算使用 `φ_C,丝 = phi_c_sign × φ_C,关节 + offset`，只旋转远端自身的贡献。回读时先解开近端穿丝耦合，再减去偏移并应用方向符号。直线状态的方向角按零处理。两段的 `phi_*_sign` 保持 −1，PMAC 轴序和 Omega 映射不变。

当前配置的 dry-run 启动信息应显示 `C tendon offset: 0 deg`。下表记录从根部看向末端时，分别按 Q 和 A 的实测方向。两段使用相同的预设平面角，C 段方向相对连接段观察。

| 两段的平面角 | Q 近端 A | A 远端 C |
| --- | --- | --- |
| 0° | 上 | 下 |
| 45° | 右上 | 左下 |
| 90° | 右 | 左 |

近端单独弯曲时，远端自身基本保持近直。分段试验只能验证相对方向，不能据此确认末端定位精度。`continuum-state-estimation` 在离线解耦后反转 C 段相对首帧的弯曲增量。该处理仅用于几何估计，无需更改 driver 的安装角或 Omega 映射。

## 开发与调试

```bash
./.venv/Scripts/python.exe -m pytest -q
```

自动回归只收集 `tests/`；`apps/test_*.py` 是按需运行的专项工具，不是日常启动入口。部分独立仿真测试依赖相邻 `surgical_continuum_robot/remote_control_ex` 项目。

键盘笛卡尔调试入口为 `apps/teleop_pvt_keyboard_pose.py`。使用时以键盘客户端替代终端 2 的 LeRobot 客户端。

`apps/test_continuum_joint_params.py` 通过命令行一次指定两段的弯曲角和弯曲平面角（`--theta-a`、`--phi-a`、`--theta-c`、`--phi-c`，单位为弧度），默认 dry-run。该脚本不支持键盘实时调节。真机执行前需退出 LeRobot 和 driver。

旧的 Omega 直连 PMAC 实验脚本已移除，Omega 统一由 LeRobot 打开。

- [LeRobot 安装与接口](docs/lerobot_integration.md)
- [机器人接口契约](docs/robot_interface_contract.md)
- [PMAC 协议与生命周期](docs/pmac_protocol_v2.md)
- [历史延迟诊断](docs/latency_diagnosis.md)
- [历史关节方向标定](docs/joint_direction_calibration.md)

`*_trial.yaml` 和历史诊断文档保留用于专项实验与追溯，不替代上述主配置和启动命令。
