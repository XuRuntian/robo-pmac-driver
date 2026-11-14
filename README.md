# robo-pmac-driver

五轴连续体机器人的 Python 上位机：Omega / LeRobot → ZMQ → 坐标映射与滤波 → DLS IK → 拉索/电机映射 → PMAC PVT。

## 当前真机遥操作基线

以下是用户确认可用的流程，命令在 **Git Bash** 中运行。driver 使用本仓库虚拟环境，LeRobot 使用自己的虚拟环境。实际映射和参数以 `config/robot_interface.yaml`、`config/omega_teleop.yaml`、`config/continuum.yaml` 为准。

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

### 复位

- 自动伸直：先停止终端 2 的 LeRobot，保持 driver 运行，按 **H**。两段弯曲归零，进给保持。
- **R**：清除指令偏移并重新建立参考，不命令电机运动。
- 手动电机复位：先退出 LeRobot 和 driver，再单独运行下面的工具。PMAC 连接不能由两个控制进程同时持有。

```bash
cd /d/project/surgical_continuum_robot/robo-pmac-driver
./.venv/Scripts/python.exe apps/keyboard_reset_motor.py --execute
```

按键与复位细节见 [并行仿真与复位](docs/parallel_teleop.md)。未采用的工作空间标定 UI、命令行工具及其 driver 加载功能已移除；当前基线不需要额外标定文件。

## 开发与调试

用于二维建模的 LeRobot 采集入口见 [建模数据采集](docs/modeling_acquisition.md)。
记录期望关节参数、PMAC 目标与编码器脉冲、RealSense RGB，以及独立采样时间。

```bash
./.venv/Scripts/python.exe -m pytest -q
```

自动回归只收集 `tests/`；`apps/test_*.py` 是按需运行的专项工具，不是日常启动入口。部分独立仿真测试依赖相邻 `surgical_continuum_robot/remote_control_ex` 项目。

`apps/debug_full_chain.py` 默认离线检查配置映射、IK、电机脉冲及 FK 往返；它不复现 driver 的启动参考、滤波和轨迹保护，不能作为遥操作验收替代。旧的 Omega 直连 PMAC 实验脚本已移除，Omega 统一由 LeRobot 打开。

- [LeRobot 安装与接口](docs/lerobot_integration.md)
- [机器人接口契约](docs/robot_interface_contract.md)
- [PMAC 协议与生命周期](docs/pmac_protocol_v2.md)
- [历史延迟诊断](docs/latency_diagnosis.md)
- [历史关节方向标定](docs/joint_direction_calibration.md)

`*_trial.yaml` 和历史诊断文档保留用于专项实验与追溯，不替代上述主配置和启动命令。
