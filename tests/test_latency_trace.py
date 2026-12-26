import csv
import importlib.util
import json
import sys
from types import SimpleNamespace
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("trace_server", ROOT / "apps/continuum_driver_server.py")
server = importlib.util.module_from_spec(spec)
spec.loader.exec_module(server)


def test_acquisition_uses_both_live_frame_maps(monkeypatch):
    monkeypatch.chdir(ROOT)
    frame = server.load_robot_interface_config("config/robot_interface.yaml").frame
    command = dict(zip(("tip_delta_" + s for s in ("x", "y", "z", "rx", "ry", "rz")), range(1, 7)))
    assert server._mapped_offset(command, frame) == [-3, -1, 2, 6, 4, 5]
    assert server._mapped_offset(None, frame) is None


@pytest.mark.parametrize("port", ["5555", "5556", "5557", "65536", "-1"])
def test_acquisition_port_checked_before_hardware(port, monkeypatch):
    monkeypatch.setattr(sys, "argv", ["driver", "--execute", "--acquisition-port", port,
                                      "--visual-state-port", "5557"])
    monkeypatch.setattr(server, "PMACRobotController", lambda _: pytest.fail("opened hardware"))
    with pytest.raises(ValueError, match="Acquisition port"):
        server.main()


def test_acquisition_live_pub_with_mock_controller(monkeypatch):
    import socket
    import zmq

    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    monkeypatch.chdir(ROOT)
    monkeypatch.setattr(sys, "argv", ["driver", "--execute", "--no-reset-keys",
                                      "--command-port", "0", "--state-port", "0",
                                      "--acquisition-port", str(port)])
    counts = [1000, 2000, 3000, 4000, 1000000]
    fake = SimpleNamespace(base_positions=counts.copy(), pvt_axis5_max_step=3000,
                           safe_boot_and_home=lambda: None, close=lambda: None,
                           read_positions=lambda: counts.copy(), last_axis5_error_abs_counts=0,
                           move_pvt_stream=lambda **kwargs: None)
    monkeypatch.setattr(server, "PMACRobotController", lambda _: fake)
    rows = []
    with zmq.Context() as context, context.socket(zmq.SUB) as sub:
        sub.setsockopt(zmq.SUBSCRIBE, b"")
        sub.connect(f"tcp://127.0.0.1:{port}")
        cycles = 0

        def receive(_):
            nonlocal cycles
            cycles += 1
            while sub.poll(0):
                rows.append(sub.recv_json())
            if len(rows) >= 3 or cycles >= 75:
                raise KeyboardInterrupt
            action = {"tip_delta_" + key: 0.0 for key in ("x", "y", "z", "rx", "ry", "rz")}
            action["tip_delta_x"] = .001
            return [dict(protocol_version=1, kind="command", action=action)]

        monkeypatch.setattr(server, "_drain_messages", receive)
        server.main()
    assert len(rows) >= 3
    for row in rows:
        st = row["status"]
        assert st["feedback_new"] and st["feedback_sequence"] == row["sequence"] + 1
        assert row["operator_ns"] <= row["submit_ns"] <= st["feedback_start_ns"] <= st["feedback_end_ns"]
        assert row["operator"] == [0, -.001, 0, 0, 0, 0]
        assert -.001 <= row["tip"][1] < 0
        assert st["feedback_pulses"] == counts
        assert row["axes"][:4] == [0] * 4
        assert row["axes"][4] == pytest.approx(8000000 / server.PMACConfig().pulses_per_meter)


@pytest.mark.parametrize("hz", [10, 25, 30, 50])
def test_snapshot_schedule_tracks_requested_rate_without_skipping_cycles(hz):
    reads = [i for i in range(500) if server._feedback_due(i, hz, 50)]
    assert reads[0] == 0
    assert len(reads) == hz * 10
    assert all(50 // hz <= b - a <= (50 + hz - 1) // hz for a, b in zip(reads, reads[1:]))


@pytest.mark.parametrize("hz", ["0", "-1", "nan", "inf", "51"])
def test_invalid_feedback_rate_rejected_before_hardware(hz, monkeypatch):
    monkeypatch.chdir(ROOT)
    monkeypatch.setattr(sys, "argv", ["driver", "--execute", "--feedback-hz", hz])
    monkeypatch.setattr(server, "PMACRobotController", lambda _: pytest.fail("opened hardware"))
    with pytest.raises(ValueError, match="feedback-hz"):
        server.main()


@pytest.mark.parametrize("mock_execute", [False, True])
@pytest.mark.parametrize("wait_mode", ["system", "windows-highres"])
@pytest.mark.parametrize("profile_trial", [False, True, 'stop_priority'])
@pytest.mark.parametrize("live_debug", [False, True])
def test_trace_dry_run_keeps_feedback_unknown_and_records_hold(tmp_path, monkeypatch, mock_execute, wait_mode, profile_trial, live_debug):
    if wait_mode == "windows-highres" and sys.platform != "win32":
        pytest.skip("Native high resolution backend requires Windows")
    path = tmp_path / "trace.csv"
    # Exercise the optional independent publisher with no consumers attached.
    import socket
    with socket.socket() as probe:
        probe.bind(('127.0.0.1',0))
        visual_port=probe.getsockname()[1]
    monkeypatch.chdir(ROOT)
    monkeypatch.setattr(sys, "argv", ["driver", "--latency-csv", str(path),
                                      "--command-port", "0", "--state-port", "0", "--wait-mode", wait_mode]
                        + (["--execute"] if mock_execute else [])
                        + (["--live-debug"] if live_debug else [])
                        + (["--visual-state-port", str(visual_port)] if live_debug else [])
                        + (["--interface-config", "config/robot_interface_stop_priority_trial.yaml" if profile_trial == 'stop_priority'
                            else "config/robot_interface_axis5_profile_trial.yaml"] if profile_trial else []))
    def forbidden(*args, **kwargs):
        raise AssertionError("Dry-run must not construct a hardware controller")
    positions = [1000, 2000, 3000, 4000, 1000000]
    fake = SimpleNamespace(base_positions=positions, pvt_axis5_max_step=5023 if profile_trial else 3000, last_axis5_error_abs_counts=0,
        safe_boot_and_home=lambda: None, close=lambda: None,
        read_positions=lambda: positions.copy(), move_pvt_stream=lambda **kwargs: None,
        protocol=SimpleNamespace(last_pvt_status=SimpleNamespace(queued=7, accepted=1),
            last_submit_timing=server.TransactionTiming(read_ms=3, sleep_ms=15, success=True),
            last_snapshot_timing=server.TransactionTiming(read_ms=4, sleep_ms=15, success=True)))
    monkeypatch.setattr(server, "PMACRobotController", (lambda _: fake) if mock_execute else forbidden)
    action = {"tip_delta_" + key: 0.0 for key in ("x", "y", "z", "rx", "ry", "rz")}
    action["tip_delta_x"] = .001
    messages = iter([dict(protocol_version=1, kind="command", action=action), None,
                     dict(protocol_version=1, kind="hold"), None])
    def receive(_):
        # One drained batch per control cycle; None marks an empty cycle.
        try:
            message = next(messages)
        except StopIteration:
            raise KeyboardInterrupt
        return [] if message is None else [message]
    monkeypatch.setattr(server, "_drain_messages", receive)
    server.main()
    with path.open(encoding="utf-8") as f:
        metadata = json.loads(f.readline()[2:])
        rows = list(csv.DictReader(f))
    assert metadata["execute"] is mock_execute
    assert metadata["feedback_hz"] == metadata["control_hz"] == 50
    assert metadata["latency_schema"] == 2
    assert metadata['wait_mode'] == wait_mode
    assert len(rows) == 4
    expected_limit = 5022.53952 if profile_trial else (3000 if mock_execute else 12556.3488)
    assert all(float(r['insertion_step_limit_counts']) == pytest.approx(expected_limit) for r in rows)
    for previous, row in zip(rows, rows[1:]):
        if profile_trial:
            assert float(row['insertion_peak_speed_m_s']) <= .004 + 1e-10
            assert float(row['insertion_peak_accel_m_s2']) <= .005 + 1e-10
        assert int(row['insertion_applied_step_counts']) == int(row['target_p5']) - int(previous['target_p5'])
        assert (row['insertion_step_clipped'] == 'True') == (
            abs(float(row['insertion_requested_step_counts'])) > expected_limit)
    if mock_execute:
        if wait_mode == 'windows-highres':
            assert callable(fake.protocol.sleep_fn)
        assert fake.protocol.trace_enabled
        assert all(row["feedback_new"] == "True" for row in rows)
        assert [int(row["feedback_sequence"]) for row in rows] == [1, 2, 3, 4]
        assert all(0 < int(row["feedback_start_ns"]) <= int(row["feedback_end_ns"]) for row in rows)
        assert all(r["feedback_p1"] == "1000" and r["queued_at_ack"] == "7" for r in rows)
        for row in rows:
            assert float(row["pvt_sleep_ms"]) == 15
            assert row["snapshot_read_ms"] == ('4' if row["feedback_new"] == 'True' else '')
            assert float(row["submit_ms"]) >= 0
            assert float(row["feedback_request_end_s"]) >= float(row["feedback_request_start_s"])
    else:
        assert all(r["pvt_sleep_ms"] == '' and r["snapshot_read_ms"] == '' for r in rows)
        assert all(r["feedback_p1"] == "" and r["queued_at_ack"] == "" for r in rows)
        assert all(r["feedback_new"] == "False" for r in rows)
        assert all(r["feedback_sequence"] == "0" and not r["feedback_end_ns"] for r in rows)
    assert float(rows[0]["raw_tip_delta_x"]) == .001
    if profile_trial == 'stop_priority':
        assert rows[0]['input_holding'] == 'True'
        assert float(rows[0]['applied_tip_delta_x']) == pytest.approx(0., abs=1e-8)
    else:
        assert 0 < float(rows[0]["applied_tip_delta_x"]) < .001
    assert rows[2]["holding"] == "True"
    assert rows[2]["target_p1"] == rows[3]["target_p1"]
    # Existing data is rejected before any controller creation or motion.
    with pytest.raises(FileExistsError):
        server.main()


def test_stop_priority_driver_cancels_static_input_and_reanchors_on_resume(tmp_path, monkeypatch):
    """Run the actual loop with hardware construction forbidden, in dry-run."""
    monkeypatch.chdir(ROOT)
    path=tmp_path/'stop_trace.csv'
    monkeypatch.setattr(sys,'argv',['driver','--interface-config','config/robot_interface_stop_priority_trial.yaml',
        '--command-port','0','--state-port','0','--latency-csv',str(path)])
    def forbidden(*args,**kwargs):
        raise AssertionError('No hardware in stop-priority integration test')
    monkeypatch.setattr(server,'PMACRobotController',forbidden)
    # Avoid wall-clock waiting; watchdog sees fresh commands on every cycle.
    monkeypatch.setattr(server.time,'sleep',lambda _:None)
    commands=[]
    for i in range(110):
        action={'tip_delta_'+k:0. for k in ['x','y','z','rx','ry','rz']}
        action['tip_delta_y']=min(i,30)*.0001
        if i>=100:action['tip_delta_y']+=(i-99)*.0001
        commands.append(dict(protocol_version=1,kind='command',action=action))
    messages=iter(commands)
    def receive(_):
        try:message=next(messages)
        except StopIteration:raise KeyboardInterrupt
        return [] if message is None else [message]
    monkeypatch.setattr(server,'_drain_messages',receive)
    server.main()
    with path.open(encoding='utf-8') as f:
        next(f);rows=list(csv.DictReader(f))
    assert all(r['input_holding']=='True' for r in rows[36:100])
    assert all(r['watchdog_holding']=='False' for r in rows)
    assert all(r['input_holding']=='False' for r in rows[100:])
    assert any(int(r['ik_feasibility_checks'])>0 for r in rows)
    assert all(int(r['ik_feasibility_checks'])==0 for r in rows if r['holding']=='True')
    for axis in range(1,6):
        assert len({r[f'target_p{axis}'] for r in rows[90:100]})==1
    # Restart continues from committed pose, not the unexecuted original offset.
    for row in rows[100:]:
        assert float(row['rotary_peak_rad_s'])<=2.5
        assert float(row['insertion_peak_accel_m_s2'])<=.005+1e-10


@pytest.mark.parametrize('guarded_ik', [False, True])
def test_rotary_jump_is_never_submitted_and_cleanup_precedes_evidence(tmp_path, monkeypatch, guarded_ik):
    monkeypatch.chdir(ROOT)
    monkeypatch.setattr(sys,'argv',['driver','--execute','--latency-csv',str(tmp_path/'trace.csv'),
        '--command-port','0','--state-port','0'] +
        (['--interface-config','config/robot_interface_stop_priority_trial.yaml'] if guarded_ik else []))
    calls=[]
    positions=[1000,2000,3000,4000,1000000]
    fake=SimpleNamespace(base_positions=positions,pvt_axis5_max_step=5023 if guarded_ik else 3000,
        safe_boot_and_home=lambda:None,close=lambda:calls.append('close'),
        move_pvt_stream=lambda **kw:calls.append('submit'),
        protocol=SimpleNamespace())
    monkeypatch.setattr(server,'PMACRobotController',lambda _:fake)
    monkeypatch.setattr(server,'_drain_messages',lambda _:[])
    original=server.ContinuumPVTMapper.build_command
    def corrupt(self,*args,**kwargs):
        result=original(self,*args,**kwargs)
        result.target_pulses[1]+=1000000
        return result
    monkeypatch.setattr(server.ContinuumPVTMapper,'build_command',corrupt)
    original_write=Path.write_text
    def observe_write(path,*args,**kwargs):
        if path.name.startswith('rotary_stop_'):
            assert calls==['close']
        return original_write(path,*args,**kwargs)
    monkeypatch.setattr(Path,'write_text',observe_write)
    with pytest.raises(server.RotaryTargetJump,match='Candidate not submitted'):
        server.main()
    assert calls==['close']
    evidence=json.loads(next(tmp_path.glob('rotary_stop_*.json')).read_text())
    assert evidence['physical_axis']==2
    assert evidence['sequence']==0
    assert evidence['execute'] is True
