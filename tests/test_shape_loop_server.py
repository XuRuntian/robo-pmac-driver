"""Exercise the real server, acquisition PUB and pose SUB with simulated encoders."""

import socket
import sys
import time
from types import SimpleNamespace

import numpy as np
import pytest
import zmq

from tests.test_driver_lifecycle import ROOT, server
from continuum_sdk.kinematics.dls_ik import rotvec_to_matrix


@pytest.mark.parametrize("mode", ["observe", "active"])
def test_pose_server_and_recenter(monkeypatch, mode):
    monkeypatch.chdir(ROOT)
    counts = [1000, 2000, 3000, 4000, 1000000]
    fake = SimpleNamespace(
        base_positions=counts,
        pvt_axis5_max_step=3000,
        safe_boot_and_home=lambda: None,
        close=lambda: None,
        read_positions=lambda: counts.copy(),
        last_axis5_error_abs_counts=0,
        move_pvt_stream=lambda **kwargs: None,
    )
    monkeypatch.setattr(server, "PMACRobotController", lambda _: fake)
    with zmq.Context() as context, context.socket(zmq.PUB) as pub, context.socket(zmq.SUB) as sub:
        port = pub.bind_to_random_port("tcp://127.0.0.1")
        with socket.socket() as probe:
            probe.bind(("127.0.0.1", 0))
            acquisition = probe.getsockname()[1]
        sub.setsockopt(zmq.SUBSCRIBE, b"")
        sub.connect(f"tcp://127.0.0.1:{acquisition}")
        monkeypatch.setattr(
            sys,
            "argv",
            [
                "driver",
                "--no-reset-keys",
                "--execute",
                "--command-port",
                "0",
                "--state-port",
                "0",
                "--acquisition-port",
                str(acquisition),
                "--shape-feedback-port",
                str(port),
                "--shape-feedback",
                mode,
            ],
        )
        action = {"tip_delta_" + k: 0.0 for k in ("x", "y", "z", "rx", "ry", "rz")}
        rows = []
        phase = "wait"
        cycles = 0
        bias_start = reset_cycle = 0

        def receive(_):
            nonlocal cycles, phase, bias_start, reset_cycle
            cycles += 1
            if cycles > 130 or (reset_cycle and cycles > reset_cycle + 6):
                raise KeyboardInterrupt
            while sub.poll(0):
                row = sub.recv_json()
                st = row["status"]
                info = st["shape_feedback"]
                rows.append(st)
                if phase == "wait" and info["state"] == "tracking":
                    phase = "bias"
                    bias_start = cycles
                tilt = 0.03 if phase == "bias" else 0.0
                ns = time.perf_counter_ns()
                p = [tilt / 30, -0.207, 0.4402 + 0.0834 + row["axes"][4]]
                pub.send_json(
                    dict(
                        kind="continuum_shape_feedback",
                        source="live",
                        version=2,
                        frame="robot",
                        stream="test",
                        run_ns=row["run_ns"],
                        feedback_sequence=st["feedback_sequence"],
                        feedback_end_ns=st["feedback_end_ns"],
                        axes=row["axes"],
                        sequence=cycles,
                        image_ns=ns,
                        received_ns=ns,
                        published_ns=ns,
                        accepted=[True, True],
                        observation_status="both",
                        tip_position_m=p,
                        base_offset_m=[0, -0.207, 0.4402],
                        tip_rotation=rotvec_to_matrix([tilt, 0, 0]).tolist(),
                    )
                )
            if phase == "bias" and cycles > bias_start + 12:
                phase = "reset"
                reset_cycle = cycles
                return [dict(protocol_version=1, kind="recenter")]
            return [dict(protocol_version=1, kind="command", action=action)]

        monkeypatch.setattr(server, "_drain_messages", receive)
        server.main()
    assert reset_cycle
    candidates = [r for r in rows if r["shape_feedback"].get("candidate_delta_m", [0])[0] < -0.0001]
    assert candidates and candidates[-1]["shape_feedback"]["candidate_z"][1] > 0.001
    initial = np.array(rows[0]["target_pulses"])
    changed = np.max(np.abs(np.array(candidates[-1]["target_pulses"]) - initial))
    assert (changed > 5) if mode == "active" else (changed <= 1)
    held = [r for r in rows if r["recenter_count"]]
    assert len(held) >= 3 and all(r["shape_feedback"]["state"] == "holding" for r in held)
    assert all(r["target_pulses"] == held[0]["target_pulses"] for r in held)
