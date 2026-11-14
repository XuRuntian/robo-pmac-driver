# LeRobot 建模数据采集

采集程序在同一台 Windows 电脑上接收 driver 的独立状态广播，并保存 RealSense RGB 原始帧。
每个 episode 包含期望关节参数、最终电机目标、实际编码器、RGB 图像和采样时间信息。
机器人运动由现有控制客户端提供，采集过程中可观察原 driver 的诊断输出。

## 环境

driver 使用本仓库环境。采集程序使用 `D:/project/lerobot/.venv/Scripts/python.exe`，
直接调用该 checkout 的 `LeRobotDataset.create/add_frame/save_episode/finalize`。
在已有 LeRobot 环境补齐本入口需要的数据集依赖可运行以下 Git Bash 命令。

```bash
uv pip install --python D:/project/lerobot/.venv/Scripts/python.exe \
  'datasets>=4.7.0,<5.0.0' 'pandas>=2.0.0,<3.0.0' \
  'pyarrow>=21.0.0,<30.0.0' 'av>=15.0.0,<16.0.0' 'jsonlines>=4.0.0,<5.0.0'
```

RealSense 采集另外使用该环境已安装的 `pyrealsense2`。

## 真机采集

在仓库根目录运行下面两组 Git Bash 命令。

终端 1 启动 driver，`--recording-port 5559` 开启独立 PUB 数据流。

```bash
./.venv/Scripts/python.exe apps/continuum_driver_server.py \
  --execute \
  --interface-config config/robot_interface.yaml \
  --wait-mode windows-highres --live-debug \
  --recording-port 5559
```

终端 2 运行采集程序。`--root` 必须指向尚不存在的目录。

```bash
/d/project/lerobot/.venv/Scripts/python.exe apps/record_modeling.py \
  --root outputs/modeling_plane_001 \
  --repo-id local/continuum_plane_001 \
  --episodes 10 --episode-seconds 30
```

等待 Ready 后，在采集终端按 Enter 开始。录制中 Enter 或 `s` 加 Enter 保存当前 episode，
`d` 加 Enter 丢弃，`q` 加 Enter 保存并退出。达到指定时长会自动保存。
`--episodes` 是最大采集尝试次数，包含丢弃的尝试。两段之间等待 Enter。
`--auto-start` 可以按时长连续采集指定次数。

RGB 默认使用原始 Color 1280×720、30 FPS、RGB8。通过 `--camera-serial` 选择设备，
通过 `--width/--height/--fps` 指定采集模式。相机内参与起始曝光设置保存到会话中。
相机已被其他程序占用时，需要先退出该程序。

可用 `--plane-calibration D:/project/realsense-centerline/calibration/目录/plane_calibration.json`
保存本次实验使用的平面标定快照。该参数负责存档，中心线计算和模型平面配准在后处理中完成。
未指定时，`session.json` 明确记录平面标定为 null，仍可采集原图。

## 输出内容

| 字段 | 类型与含义 |
| --- | --- |
| `observation.desired_joint` | float64，`[d, theta_a, phi_a, theta_c, phi_c]`，单位 m、rad |
| `observation.target_pulses` | int64，物理轴 1～5 实际提交目标 |
| `observation.encoder_pulses` | int64，物理轴 1～5 最近一次反馈 |
| `observation.images.rgb` | RGB 原始像素，以无损 PNG 嵌入 LeRobot Parquet |
| `acquisition.*` | int64 时间戳、控制/反馈/相机序号、匹配时间差、累计丢帧数及状态 |
| `camera.device_timestamp_ms` | 相机设备时间，float64 毫秒 |
| `camera.timestamp_domain` | RealSense 报告的时间域 |
| `desired_joint_source` | `ik`、`hold` 或 `straighten` |

正常运动时，期望关节参数取执行限幅前的 IK 解。保持时取保持目标反解关节，
H 伸直时取该周期斜坡目标。最终电机脉冲始终来自实际提交值。
`recenter_count`、`straighten_count` 和 `straighten_active` 保留参考变化与伸直状态。

数据集根目录的 `acquisition/` 包含以下文件。

- `session.json` 保存机器人配置、基准脉冲、轴映射、换算系数、相机内参、平面标定快照、
  软件版本、采集参数和每次 episode 的状态。
- `robot.jsonl` 首行保存机器人元数据，后续保存接收到的全部控制周期数据，
  包括 PVT 端点速度、段时长和相机帧之间的机器人样本。
- `frames.jsonl` 保存每张已交给数据集的图像编号、关联控制序号和原始像素 SHA256。
  丢弃尝试仍保留这份审计记录，通过 `attempt` 和会话状态辨认。

LeRobot 默认读取图片会得到归一化张量。中心线处理可以读取 Parquet 中嵌入的 PNG，
获得与采集时一致的 uint8 RGB 像素。保存后的临时图片由 LeRobot 清理。

## 时间匹配与异常

所有主机时间使用 `time.perf_counter_ns()`。相机在 SDK 交付帧后立即记录时间，随后复制图像。
每张图选取交付时刻之前最近的机器人发布样本，`match_delta_ns` 保存对应时间差。
`feedback_start_ns/end_ns` 保存编码器读取请求的起止区间。
设备曝光时刻与主机交付时刻之间的延迟需要后续实验测量。

LeRobot 自带的 `timestamp` 按 `frame_index/fps` 生成，实验同步使用额外保存的真实时间字段。
默认约 10 Hz 的实机反馈可能被多个 RGB 帧引用，独立 `feedback_sequence` 用于识别重复反馈。
`--max-sample-age-ms` 默认 300，控制样本或编码器读取超过该时间会结束采集并记录原因。

SUB 接收器记录控制序号间隙，相机记录设备帧号间隙。图像队列溢出、设备错误、driver
会话变化或断流会将会话标为 failed。Ctrl+C 标为 interrupted。
程序会尝试保存已完成的当前 episode 帧并关闭数据集，状态写入 `session.json`。
丢弃 episode 会清空 LeRobot 缓冲，已有目录拒绝覆盖。

## 离线验证

先启动一个 dry-run driver。

```bash
./.venv/Scripts/python.exe apps/continuum_driver_server.py \
  --recording-port 5559 --no-reset-keys
```

在另一终端运行模拟 RGB 采集。模拟模式要求 driver 也处于 dry-run，数据集会标记 simulated。

```bash
/d/project/lerobot/.venv/Scripts/python.exe apps/record_modeling.py \
  --root outputs/modeling_smoke_001 --simulate --auto-start \
  --episodes 2 --episode-seconds 2 --width 64 --height 48

/d/project/lerobot/.venv/Scripts/python.exe apps/check_modeling_dataset.py \
  outputs/modeling_smoke_001
```

检查程序逐帧比对关节值、原始脉冲、时间戳以及 RGB 像素哈希。真实采集后可用同一命令检查。
当前软件验证覆盖模拟 driver、模拟 RGB、数据集保存/回读、丢弃及断流路径。
RealSense 实机持续采集吞吐和曝光时间同步需要上机验证。

## 电机点动采集与 Rerun 回看

关闭 RealSense Viewer，结束其他占用 PMAC 的 driver。以下命令使用 Git Bash。
先在采集终端启动等待，之后启动点动程序，避免全局键盘监听期间输入采集命令。

```bash
cd /d/project/surgical_continuum_robot/robo-pmac-driver
/d/project/lerobot/.venv/Scripts/python.exe apps/record_modeling.py \
  --root outputs/jog_record_001 --auto-start --episode-seconds 30
```

采集端等待机器人数据默认 120 秒，可用 `--robot-wait-seconds` 调整。
出现等待提示后，在另一终端执行预先准备的点动命令。

```bash
cd /d/project/surgical_continuum_robot/robo-pmac-driver
./.venv/Scripts/python.exe apps/keyboard_reset_motor.py --execute --recording-port 5559
```

原有按键和运动计算保持原有行为。新增可选广播提供电机目标与独立读取的编码器，
采集端收到数据后自动记录 30 秒 RGB，无实时预览。每次使用新的输出目录。
点动模式的关节参数由电机目标反解，`desired_joint_source=motor_target_inverse`，
参考启动时姿态。编码器默认 10 Hz，RGB 默认 1280×720、30 FPS。
图像使用 LeRobot 的 4 个异步写入线程，避免 PNG 编码阻塞逐帧采集。
可用 `--image-writer-threads` 调整线程数。采集结束后会等待图像写入并打包数据集，
以 `Dataset completed` 为保存完成标志。

完成后退出点动程序，使用 LeRobot 自带的 Rerun 可视化入口回看数据。

```bash
/d/project/lerobot/.venv/Scripts/python.exe apps/check_modeling_dataset.py outputs/jog_record_001
/d/project/lerobot/.venv/Scripts/python.exe -m lerobot.scripts.lerobot_dataset_viz \
  --repo-id local/continuum_modeling --root outputs/jog_record_001 \
  --episode-index 0 --num-workers 0
```

数据由 `LeRobotDataset` 保存，RGB 采用支持的无损 image 特征。
自带可视化入口显示 RGB 图像，目前不会自动绘制自定义的目标脉冲、编码器等字段。
这些字段及时间戳保留在数据集中。

## 连续体关节参数键盘采集

`apps/keyboard_continuum_joint.py` 直接控制 `[d, theta_a, phi_a, theta_c, phi_c]`。
启动前退出其他 PMAC 控制程序。启动时的电机位置作为增量参考，初始物理形状可由图像记录。
默认 dry-run，先查看打印的逻辑轴映射，再使用 `--execute` 上机。

```bash
./.venv/Scripts/python.exe apps/keyboard_continuum_joint.py --phi-a-deg 0 --phi-c-deg 0
```

按 Esc 退出 dry-run。先启动采集终端，再在 120 秒内启动关节控制终端。

```bash
/d/project/lerobot/.venv/Scripts/python.exe apps/record_modeling.py \
  --root "outputs/joint_record_$(date +%Y%m%d_%H%M%S)" --auto-start --episode-seconds 30
```

```bash
./.venv/Scripts/python.exe apps/keyboard_continuum_joint.py \
  --execute --recording-port 5559 --phi-a-deg 0 --phi-c-deg 0
```

Q/W 减小/增加 theta A，A/S 减小/增加 theta C，C/V 减小/增加插入量。
Shift 为 0.2 倍速，空格保持，Esc 退出。键盘为全局监听，启动后避免输入其他命令。
默认弯曲速度 35 度/秒，插入速度 5 mm/s。限幅读取 `config/continuum.yaml` 的 geometry 配置，
当前 theta A 为 0–180 度、theta C 为 0–90 度，插入量为启动参考的 0–255 mm。
可用 `--max-theta-a-deg`、`--max-theta-c-deg`、`--max-d-mm` 调整范围，设为 0 可锁定该参数。
两个 phi 在整次运行中固定，命令行单位为度，需根据实机方向选择与相机平面匹配的角度。
保存的关节参数单位为米和弧度，`desired_joint_source=joint_keyboard`，记录直接下发的关节目标。
这些目标表示从控制程序启动参考起累计的模型驱动增量。固定 phi 与 theta 一起描述弯曲分量增量，
初始弯曲方向不同时，theta 数值不能直接解释为真实弯曲角的变化。
目标脉冲与编码器保存 PMAC 原始绝对计数，`session.json` 中的 `robot.base_pulses` 保存启动参考。
与图像比较时选择同一参考时刻，分别对编码器、目标和视觉形状作差。
如果采集开始前已经运动，应使用第一帧匹配的目标和编码器重新作差。
编码器和 RGB 继续通过原采集程序记录，回看及中心线提取流程相同。

## 按 episode 绑定平面标定

`--plane-calibration PATH` 提供默认标定，各 episode 开始时保存独立快照。
PATH 支持标定目录（例如 `D:/project/realsense-centerline/calibration/plane_20261112_01`）、
其中的 `plane` 子目录或具体 JSON 文件。传标定目录时会自动找到 `plane/plane_calibration.json`。
`--episode-calibration` 和 `set_episode_calibration.py` 同样支持目录，记录中保存实际 JSON 路径与内容快照。
指定多段不同标定时，使用可重复的 `--episode-calibration INDEX=PATH` 覆盖对应段。
编号是保存后的 episode index，从 0 开始，丢弃后重录仍使用该编号。

```bash
/d/project/lerobot/.venv/Scripts/python.exe apps/record_modeling.py \
  --root outputs/planar_session_001 --episodes 2 --episode-seconds 30 \
  --episode-calibration "0=D:/project/realsense-centerline/calibration/pose_a/plane/plane_calibration.json" \
  --episode-calibration "1=D:/project/realsense-centerline/calibration/pose_b/plane/plane_calibration.json"
```

上例路径需替换为实际文件。交互模式按 Enter 开始每段，切换相机姿态后使用对应标定。
相机和运动平面保持相同设置时可以复用同一标定。
各段快照保存在 `acquisition/session.json` 的 `episodes` 记录中，包含 JSON 内容、原文件路径及 SHA256。
采集命令启动时读取文件内容，之后修改原文件不会改变本次已加载的快照。
RGB 导出、视频导出及增量处理按 episode 选择快照，旧数据自动回退到原 session 级标定。

已有数据可以在采集完成后绑定或更正指定 episode 的标定。

```bash
/d/project/lerobot/.venv/Scripts/python.exe apps/set_episode_calibration.py \
  outputs/你的采集目录 --episode 0 \
  --plane-calibration D:/project/realsense-centerline/calibration/对应标定/plane/plane_calibration.json
```

绑定后重新生成所需的导出与增量目录，使它们携带更新后的快照。
标定绑定提供像素转物理坐标所需的数据关联。

## 离线中心线与 FK 分析

完成采集和数据校验后，在 `realsense-centerline` 中运行统一入口。

```bash
cd /d/project/realsense-centerline
./.venv/Scripts/python.exe scripts/workflow_rgb_2d.py
```

菜单 4 输入 LeRobot 数据集目录，自动读取 RGB、时间戳和 episode 标定，再进行根部、分界点、末端三点初始化。中心线提取、平面转换和曲率增量分析由该仓库维护。

本仓库维护机器人控制、运动学与轴映射、反馈发布、LeRobot 采集和标定关联。离线分析通过保存的配置与实际编码器数据复用运动学模块。
