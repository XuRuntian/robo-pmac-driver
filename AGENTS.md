# 调试记忆

## 全链路验证

使用 `apps/debug_full_chain.py` 验证 `外部笛卡尔目标 -> 坐标变换 -> DLS IK -> tendon/motor 映射 -> PMAC 轴顺序/符号 -> 脉冲 -> 反馈反解 -> FK`。默认 dry-run；只有确认打印的逻辑轴到物理轴映射后才使用 `--execute`。

`PMACConfig` 当前映射为逻辑 `[alpha1, alpha2, alpha3, alpha4, d]` 到物理 `[2, 1, 3, 4, 5]`，符号 `[+, -, -, -, +]`。任何新调试程序必须通过 `ContinuumAxisMapper`，不能按数组下标直接生成 PMAC 脉冲。

当前真机遥操作以 README 的两终端命令为基线，用户已确认可用。不得依据历史文档或独立仿真表现修改真机映射。driver 读取 `config/robot_interface.yaml`：平移 `zxy / [-1,-1,1]`，旋转 `zxy / [1,1,1]`；Omega 读取 `config/omega_teleop.yaml`。这些是当前操作映射，不应强行解释为同一几何基变换。Ry 指令禁用，Rx/Rz 用于 tip-axis tilt。键盘姿态测试使用 U/J=世界 Rx、I/K=世界 Rz。

未采用的工作空间标定 UI、命令行工具与 driver 标定文件加载功能已移除。保留 H 伸直、R 清指令偏移，以及独立的 `apps/keyboard_reset_motor.py` 手动复位。历史诊断和 trial 配置不作为日常启动依据。

当前硬件测试采用牵引孔半径 `0.00215 m`、线轴直径 `0.012 m`；这两个参数必须与 `tdrc_robot_system/scripts/hardware/interactive_pmac_joint_test.py` 保持一致。

`tdrc_robot_system` 的 bridge 接收弧度目标时必须同时处理 `base_positions`、`axis_order` 和 `axis_signs`；不能把弧度直接转换成绝对脉冲。
