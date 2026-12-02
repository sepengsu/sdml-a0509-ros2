import hashlib
import json
from pathlib import Path
import sys
import types

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from sim_real_gap_getting.front_real_batch import (prepare_front_real_batch,
                                                   run_prepared_real_batch)
from sim_real_gap_getting import front_real_batch
from sim_real_gap_getting.real_execute import validate_real_plan
from sim_real_gap_getting import real_execute
from sim_real_gap_getting.trajectory import load_trajectory


FRONT = Path(__file__).resolve().parents[1] / "examples/front"
SMALL = Path(__file__).resolve().parents[1] / "examples/small_joint_1.json"


def test_supervised_trial_requires_matching_preflight_file_hash(tmp_path):
    path = tmp_path / "practice_ag145.json"
    report_path = tmp_path / "preflight.json"
    data = json.loads(SMALL.read_text(encoding="utf-8"))
    data.update({"gripper_type": "ag145", "execution_scope": "supervised_real_trial",
                 "real_motion_validated": False, "physical_preflight_report": str(report_path)})
    path.write_text(json.dumps(data), encoding="utf-8")
    sha = hashlib.sha256(path.read_bytes()).hexdigest()
    report_path.write_text(json.dumps({
        "status": "ready_for_supervised_trial", "ready_for_supervised_trial": True,
        "tool": "ag145", "arm_scene": str(SMALL),
        "arm_scene_sha256": hashlib.sha256(SMALL.read_bytes()).hexdigest(),
        "files": {"cycle": {"path": str(path), "sha256": sha}}
    }), encoding="utf-8")
    assert validate_real_plan(load_trajectory(path), "ag145", supervised_trial=True)
    data["description"] = "changed after preflight"
    path.write_text(json.dumps(data), encoding="utf-8")
    with pytest.raises(ValueError, match="differs from the preflight"):
        validate_real_plan(load_trajectory(path), "ag145", supervised_trial=True)


def test_real_batch_refuses_blocked_report(tmp_path):
    path = tmp_path / "preflight.json"
    path.write_text(json.dumps({"status": "blocked", "ready_for_supervised_trial": False}),
                    encoding="utf-8")
    with pytest.raises(ValueError, match="has not passed"):
        run_prepared_real_batch(path)


def test_ag145_f1_stays_blocked_with_400mm_corridor_and_side_margins(tmp_path,
                                                                      monkeypatch):
    audit = json.loads((FRONT / "a0509_front_gripper_clearance.json").read_text())
    monkeypatch.setattr(front_real_batch, "audit_front_grippers", lambda *a, **k: audit)
    scene = tmp_path / "scene.xml"
    scene.write_text("<mujoco/>", encoding="utf-8")
    path = prepare_front_real_batch(
        FRONT, scene, tmp_path,
        tool="ag145", profiles=("f1_slow_forward",), repeats=1,
        corridor_y_min_mm=-150, corridor_y_max_mm=250,
        lower_obstacle_top_z_mm=0,
        physical_tool_confirmed=None, other_obstacles_clear_confirmed=None)
    report = json.loads(path.read_text(encoding="utf-8"))
    assert report["status"] == "blocked"
    assert not report["ready_for_supervised_trial"]
    assert any("20 mm side margins" in reason
               for reason in report["model_checks"]["f1_slow_forward"]["reasons"])
    assert not report["files"]


@pytest.mark.parametrize(("collection", "tool", "speed", "duration"), [
    ("block_02", "none", 1.25, 11.2), ("pilot", "mdpg_1s1", 1.4, 10.0), (None, "ag145", 1.0, 14.0),
])
def test_real_batch_saves_session_measurements_by_profile_and_repeat(tmp_path, monkeypatch, collection, tool,
                                                                   speed, duration):
    profile = "f2_medium_forward"
    scene = tmp_path / "scene.xml"
    scene.write_text("<mujoco/>", encoding="utf-8")
    check = {"whole_robot_lateral_y_min_mm": -50, "whole_robot_lateral_y_max_mm": 50,
             "minimum_model_z_mm": 100, "model_contact_steps_without_lower_obstacle": 0,
             "tool_mass_simulation_preflight": {"passed": True}, "model_clearance_passed": True}
    confirmation = True if collection is None else None
    audited = {}

    def audit_selected_tool(*args, tools, trajectory_overrides, **kwargs):
        assert tools == (tool,)
        assert set(trajectory_overrides) == ({profile} if speed != 1.0 else set())
        audited.update(trajectory_overrides)
        return {"tools": {tool: {"paths": {front_real_batch.SETUP: check, profile: check}}}}

    monkeypatch.setattr(front_real_batch, "audit_front_grippers", audit_selected_tool)

    def completed_runner(command, **kwargs):
        assert ("--operator-confirmed" in command) == (confirmation is True)
        assert command[command.index("--gripper-type") + 1] == tool
        folder = Path(command[command.index("--output-dir") + 1])
        samples = folder / "f2_real_execution_stub_samples.jsonl"
        samples.write_text('{"real_rt": {}}\n', encoding="utf-8")
        record = folder / "f2_real_execution_stub.json"
        record.write_text(json.dumps({"result": "completed", "samples_file": str(samples)}), encoding="utf-8")
        return types.SimpleNamespace(poll=lambda: 0, returncode=0)

    monkeypatch.setattr(front_real_batch.subprocess, "Popen", completed_runner)
    session = tmp_path / "20261203_A0509_Real"
    preflight = prepare_front_real_batch(
        FRONT, scene, session, tool=tool, profiles=(profile,), repeats=2,
        corridor_y_min_mm=-200, corridor_y_max_mm=200, lower_obstacle_top_z_mm=0,
        physical_tool_confirmed=confirmation, other_obstacles_clear_confirmed=confirmation,
        collection=collection, f2_speed_scale=speed)
    report = json.loads(preflight.read_text(encoding="utf-8"))
    assert report["physical_tool_confirmed_by_operator"] is confirmation
    assert report["other_obstacles_clear_confirmed_by_operator"] is confirmation
    cycle = load_trajectory(Path(report["files"][profile]["path"]))
    assert validate_real_plan(cycle, tool, supervised_trial=True)
    original_cycle = load_trajectory(FRONT / f"a0509_front_{profile}.json")
    assert cycle.duration_s == duration
    assert report["f2_speed"] == {"requested_scale": speed, "applied_scale": speed, "duration_s": duration}
    if speed != 1.0:
        assert cycle.points == audited[profile].points
    for step in range(5):
        original_point = original_cycle.points[step * (len(original_cycle.points) - 1) // 4]
        adjusted_point = cycle.points[step * (len(cycle.points) - 1) // 4]
        assert adjusted_point.q_rad == pytest.approx(original_point.q_rad)
        assert adjusted_point.dq_rad_s == pytest.approx(tuple(value * speed for value in original_point.dq_rad_s))
        assert adjusted_point.ddq_rad_s2 == pytest.approx(tuple(value * speed**2 for value in original_point.ddq_rad_s2))
    manifest_path = run_prepared_real_batch(preflight)
    assert manifest_path.parent == preflight.parent
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert manifest["result"] == "completed"
    assert manifest["f2_speed"] == report["f2_speed"]
    run_dir = preflight.parent
    folders = [Path(segment["output_dir"]) for segment in manifest["segments"]]
    if collection is None:
        assert run_dir.parent == session
        assert folders == [run_dir / "data" / f"{index:02d}_{name}"
                           for index, name in enumerate((front_real_batch.SETUP, profile, profile))]
    else:
        assert run_dir.parent == session / "metadata"
        assert manifest["collection"] == collection
        assert {path.name for path in session.iterdir()} == {
            "metadata", "robot_setup_photos", "pilot", "block_01", "block_02", "block_03",
            "additional_J1", "static_postures", "rosbag",
        }
        for block in front_real_batch.REAL_BLOCKS:
            assert {path.name for path in (session / block).iterdir()} == {"F1", "F2", "F3", "F4"}
        profile_dir = session / collection / "F2" / run_dir.name
        assert folders == [run_dir / front_real_batch.SETUP, profile_dir / "repeat_01", profile_dir / "repeat_02"]
        with pytest.raises(FileExistsError):
            run_prepared_real_batch(preflight)
        assert json.loads(manifest_path.read_text(encoding="utf-8")) == manifest
    for segment in manifest["segments"]:
        assert Path(segment["samples_file"]).is_file()
        assert (Path(segment["output_dir"]) / "runner.log").is_file()


def test_supervised_runner_can_start_without_claiming_operator_confirmation(monkeypatch):
    calls = []

    def execute(trajectory, tool, output_dir, **kwargs):
        calls.append(kwargs)
        return Path(output_dir) / "execution.json"

    monkeypatch.setattr(real_execute, "execute", execute)
    arguments = ["--trajectory", str(SMALL), "--gripper-type", "none", "--output-dir", "/tmp"]
    with pytest.raises(SystemExit):
        real_execute.main(arguments)
    assert calls == []
    assert real_execute.main([*arguments, "--supervised-trial"]) == 0
    assert calls[0]["supervised_trial"] is True
    assert calls[0]["operator_confirmed"] is None


def test_rt_command_session_matches_100hz_and_restores_monitoring(monkeypatch):
    service_names = ("StopRtControl", "SetRtControlInput", "SetRtControlOutput",
                     "StartRtControl")
    srv = types.ModuleType("dsr_msgs2.srv")
    for name in service_names:
        setattr(srv, name, type(name, (), {}))
    package = types.ModuleType("dsr_msgs2")
    package.srv = srv
    monkeypatch.setitem(sys.modules, "dsr_msgs2", package)
    monkeypatch.setitem(sys.modules, "dsr_msgs2.srv", srv)
    calls = []
    monkeypatch.setattr(real_execute, "_call", lambda _node, typ, name, **kwargs:
                        calls.append((typ.__name__, name, kwargs)))
    real_execute._set_rt_session(object(), streaming=True)
    real_execute._set_rt_session(object(), streaming=False)
    assert [item[0] for item in calls] == list(service_names) * 2
    assert calls[1][2]["request_fields"]["period"] == 0.01
    assert calls[2][2]["request_fields"]["period"] == 0.01
    assert calls[5][2]["request_fields"]["period"] == 0.0
    assert calls[6][2]["request_fields"]["period"] == 0.001
