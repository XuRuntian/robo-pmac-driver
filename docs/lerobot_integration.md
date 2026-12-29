# LeRobot integration

The operator-confirmed hardware startup commands and reset workflow are maintained
in [README](../README.md). Use `config/robot_interface.yaml` and
`config/omega_teleop.yaml`; trial configurations are separate experiments.
[Parallel teleoperation](parallel_teleop.md) describes optional independent simulation.

## Installation

Keep the driver and LeRobot environments separate. Install the local plugins into
the existing LeRobot environment (Git Bash):

```bash
uv pip install --python D:/project/lerobot/.venv/Scripts/python.exe \
  -e D:/project/surgical_continuum_robot/robo-pmac-driver/integrations/lerobot_robot_continuum \
  -e D:/project/surgical_continuum_robot/robo-pmac-driver/integrations/lerobot_teleoperator_omega_continuum
```

Registered types are `continuum_pmac` and `omega_continuum`. The CLI uses
`--robot.type` and `--teleop.type`. The driver alone owns PMAC; LeRobot alone
opens Omega. PMAC requires the paired [protocol v2](pmac_protocol_v2.md) project.

## Configuration and interface

- Command input: port 5555; state output: port 5556.
- Optional local recording PUB: add `--acquisition-port 5559` to the driver.
  Run the sibling `continuum-data-acquisition/record.py` with the LeRobot
  Python environment for synchronized WiserScope recording. Port 5556 is
  PUSH, so a second reader would compete with teleoperation for messages.
- Optional raw Omega broadcast: port 5558. Independent ideal simulation: port 5557.
- Driver PVT production targets 50 Hz. The driver requests a fresh PMAC snapshot after each submission by default. Use `--feedback-hz 10` for a lower rate. The maximum is the configured control rate.
- The state message's `status` and latency CSV expose `feedback_new`, `feedback_sequence`, `feedback_start_ns` and `feedback_end_ns`. Timestamps bound the read on the host perf_counter clock. Reused samples retain their sequence and timestamps. Dry-run uses sequence zero and no read timestamps.
- Default command watchdog: 0.2 s, then hold.
- Commands: six tip offsets, translation in metres and rotation vectors in radians.
- Actuator observations: logical axes 1-4 in radians, axis 5 in metres.

Omega mapping, gain and clutch handling are configured in `omega_teleop.yaml`.
Rotation input slots are wrist joint deltas, not a geometric WORLD orientation.
The driver independently reads translation/rotation maps from `robot_interface.yaml`.
Do not replace these mappings with historical hard-coded axis conversions.
Rx/Rz magnitude caps are currently null; Ry is disabled. Translation bounds,
rate limits, IK geometry limits and execution guards remain configured in the driver.
The main configuration's rotary anomaly threshold is 5.2 rad/s; this is a software
trip threshold, not a motor rating. Trial configurations may use other values.

Startup captures the current rotary encoder positions as logical zero. Insertion
uses `initial_position.insertion_zero_pulses` when configured. Startup does not
return to a stored pose. A reconnecting LeRobot client preserves the driver's
applied offset by default (`preserve_applied_action_on_connect`).
See the [interface contract](robot_interface_contract.md) for message semantics.

## Offline connection check

Start the README driver command without `--execute`, then run:

```bash
/d/project/lerobot/.venv/Scripts/python.exe \
  integrations/lerobot_robot_continuum/examples/smoke_test.py
```

This sends a zero Cartesian offset and reads observations. Run it as the only
command client, not alongside an active teleoperation client.

## Record Without Cameras

First validate the complete software recording path without video, Hub upload,
or Omega hardware. Keep the PMAC driver in dry-run mode and add
`--teleop.simulate=true`:

```powershell
cd D:\project\lerobot
lerobot-record `
  --robot.type=continuum_pmac `
  --robot.id=continuum_robot `
  --robot.remote_ip=127.0.0.1 `
  --teleop.type=omega_continuum `
  --teleop.id=omega_master `
  --teleop.simulate=true `
  --teleop.omega_config=D:/project/surgical_continuum_robot/robo-pmac-driver/config/omega_teleop.yaml `
  --teleop.rotation_deadband_rad=0.01 `
  --dataset.repo_id=local/continuum_omega_test `
  --dataset.root=D:/project/lerobot_data/continuum_omega_test `
  --dataset.single_task="Continuum robot Omega teleoperation test" `
  --dataset.fps=30 `
  --dataset.episode_time_s=20 `
  --dataset.reset_time_s=10 `
  --dataset.num_episodes=2 `
  --dataset.video=false `
  --dataset.push_to_hub=false `
  --play_sounds=false
```

For a real Omega recording, remove `--teleop.simulate=true`. `lerobot-record`
samples the Omega and records at 30 Hz. The independent driver continues
producing PMAC PVT segments at 50 Hz.

## Record With A Camera

After the no-camera recording succeeds, add a camera:

```powershell
lerobot-record `
  --robot.type=continuum_pmac `
  --robot.id=continuum_robot `
  --robot.remote_ip=127.0.0.1 `
  --robot.cameras="{front: {type: opencv, index_or_path: 0, width: 640, height: 480, fps: 30}}" `
  --teleop.type=omega_continuum `
  --teleop.id=omega_master `
  --dataset.repo_id=local/continuum_omega_camera `
  --dataset.root=D:/project/lerobot_data/continuum_omega_camera `
  --dataset.single_task="Continuum robot Omega teleoperation" `
  --dataset.fps=30 `
  --dataset.episode_time_s=60 `
  --dataset.reset_time_s=20 `
  --dataset.num_episodes=10 `
  --dataset.video=true `
  --dataset.streaming_encoding=true `
  --dataset.encoder_threads=2 `
  --dataset.push_to_hub=false `
  --play_sounds=false
```

The default recorded action is the six-field Cartesian tip offset. Translation
is in meters; world-frame `rx/rz` are tip-direction rotation-vector commands in radians,
while the WORLD `ry` command is disabled by configuration. The recorded robot
state contains axes 1-4 in radians and axis 5 in meters.

## Optional target / feedback viewer

For the independent ideal simulation, follow [parallel teleoperation](parallel_teleop.md).
For a driver target or encoder-derived view, add `--visual-state-port 5557` to the
README driver command instead, and run:

```bash
./.venv/Scripts/python.exe apps/view_robot_mujoco.py --source target
# Or: --source feedback
```

Do not run the independent simulation publisher on the same port simultaneously.
The viewer uses the sibling project's model and requires MuJoCo. It does not
open Omega or PMAC. Target/feedback displays are model reconstructions, not
measured robot shape; independent ideal simulation is not a hardware feedback mirror.

## Offline shape replay in the viewer

The optional `shape-replay` source reads `continuum_shape_feedback` v1 on
`tcp://127.0.0.1:5560`. It accepts only recorded estimates in the robot frame.
The viewer uses the equivalent five joint values at unit scale. The last pose
freezes on timeout. This path does not start the PMAC server or send commands.
The joint order is `[d, theta_a, phi_a, theta_c, phi_c]` in metres and radians.
Here `feedback_joint` represents estimated geometry. The optional
`bend_convention` reports the estimator's encoder input model (`opposed` or
`driver`). With `opposed`, the optional `c0_driver_rad` pair records the
nominal C bend at frame zero. The estimator has already reversed the C changes
about that reference. Older `opposed` recordings use a zero reference.
The viewer consumes the geometry directly, without applying another offset or
rotation. The replay reference is independent of the driver's tendon offset.

From this repository, with the sibling camera simulator installed, start the viewer.

```bash
PYTHONPATH=src uv run --no-sync --with 'mujoco>=3.9,<4' \
  python apps/view_robot_mujoco.py --source shape-replay --view tip \
  --xml ../continuum-camera-sim/model/continuum_robot/mjcf/scene_main.xml
```

In a second terminal, publish a recording from `continuum-state-estimation`.

```bash
uv run --no-sync continuum-shape-feedback publish --imm-dir outputs/imm/221549
```

The existing `ideal`, `target` and `feedback` sources still default to port 5557.

## Diagnostics

`--live-debug` shows the current IK and execution state. `--latency-csv` records
per-cycle evidence and a configuration snapshot. A rotary guard trip rejects the
candidate and ends the session; a `rotary_stop_<timestamp>.json` file records the
rejected segment. See [historical latency investigations](latency_diagnosis.md)
for prior experiments, not current startup settings.
