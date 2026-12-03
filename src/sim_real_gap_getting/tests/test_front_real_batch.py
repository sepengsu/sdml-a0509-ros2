import hashlib
import json
import math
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
from sim_real_gap_getting.trajectory import load_trajectory, resample_uniform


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


def test_real_batch_reports_rt_failure_before_record_exists(tmp_path, monkeypatch):
    report_path = tmp_path / "run_plan.json"
    report_path.write_text(json.dumps({
        "status": "ready_for_supervised_trial", "ready_for_supervised_trial": True,
        "experiment_id": "missing_rt", "tool": "none",
        "arm_scene": str(SMALL), "arm_scene_sha256": hashlib.sha256(SMALL.read_bytes()).hexdigest(),
        "profiles": [front_real_batch.F2_PROFILE], "repeats_per_profile": 1,
        "files": {front_real_batch.SETUP: {"path": str(SMALL), "sha256": hashlib.sha256(SMALL.read_bytes()).hexdigest()}},
    }), encoding="utf-8")
    reason = "real RT preflight failed: actual_joint_position, time_stamp"

    def failed_runner(*args, stdout, **kwargs):
        stdout.write(f"[INFO] ROS node started\nReal execution failed: {reason}\n")
        return types.SimpleNamespace(poll=lambda: 2, returncode=2)

    monkeypatch.setattr(front_real_batch.subprocess, "Popen", failed_runner)
    with pytest.raises(RuntimeError, match=reason):
        run_prepared_real_batch(report_path)
    manifest = json.loads((tmp_path / "manifest.json").read_text(encoding="utf-8"))
    assert manifest["result"] == "aborted"
    assert manifest["segments"][0]["reason"] == reason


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


@pytest.mark.parametrize(("tool", "profile", "speed", "blocker"), [
    ("none", front_real_batch.HOME, 1.0, None),
    ("none", front_real_batch.F2_PROFILE, 1.0, None),
    ("mdpg_1s1", front_real_batch.F2_PROFILE, 1.0, None),
    ("none", front_real_batch.F2_PROFILE, 1.25, "1.25×에서 모델 추종 또는 토크 한계 초과"),
    ("mdpg_1s1", front_real_batch.F2_PROFILE, 1.40, "1.40×에서 모델 추종 또는 토크 한계 초과"),
    ("ag145", front_real_batch.F2_PROFILE, 1.0, "작업대 여유 5.74 mm"),
])
def test_stored_limits_prepare_direct_run_without_model_simulation(tmp_path, monkeypatch,
                                                                 tool, profile, speed, blocker):
    packages = types.ModuleType("ament_index_python.packages")
    packages.get_package_share_directory = lambda package: str(FRONT.parents[2] / "doosan-robot2" / package)
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", packages)

    def unexpected_audit(*args, **kwargs):
        pytest.fail("direct collection reran the model audit")

    monkeypatch.setattr(front_real_batch, "audit_front_grippers", unexpected_audit)
    path = prepare_front_real_batch(
        FRONT, None, tmp_path, tool=tool, profiles=(profile,), repeats=1,
        corridor_y_min_mm=-300, corridor_y_max_mm=300, lower_obstacle_top_z_mm=400,
        physical_tool_confirmed=None, other_obstacles_clear_confirmed=None,
        collection="pilot", f2_speed_scale=speed)
    assert path.name == "run_plan.json"
    report = json.loads(path.read_text(encoding="utf-8"))
    assert report["ready_for_supervised_trial"] == (blocker is None)
    if blocker is None:
        cycle = load_trajectory(report["files"][profile]["path"])
        assert validate_real_plan(cycle, tool, supervised_trial=True)
    else:
        assert not report["files"]
        assert any(blocker in reason for check in report["model_checks"].values() for reason in check["reasons"])


@pytest.mark.parametrize(("tool", "collection", "table_z"), [("ag145", "Ag145", 300), ("mdpg_1s1", "mDPG", 400)])
def test_all_collection_uses_the_configured_wide_corridor(tmp_path, monkeypatch, tool, collection, table_z):
    packages = types.ModuleType("ament_index_python.packages")
    packages.get_package_share_directory = lambda package: str(FRONT.parents[2] / "doosan-robot2" / package)
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", packages)

    plan_path = prepare_front_real_batch(
        FRONT, None, tmp_path, tool=tool, profiles=front_real_batch.PROFILE_NAMES, repeats=1,
        corridor_y_min_mm=-500, corridor_y_max_mm=500, lower_obstacle_top_z_mm=table_z,
        physical_tool_confirmed=None, other_obstacles_clear_confirmed=None,
        collection=collection, return_home_between_profiles=True)
    plan = json.loads(plan_path.read_text())
    assert plan["ready_for_supervised_trial"]
    assert set(plan["files"]) == {front_real_batch.SETUP, front_real_batch.HOME, *front_real_batch.PROFILE_NAMES}


def test_mdpg_collection_audits_a_changed_mount(tmp_path, monkeypatch):
    packages = types.ModuleType("ament_index_python.packages")
    packages.get_package_share_directory = lambda package: str(FRONT.parents[2] / "doosan-robot2" / package)
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", packages)
    mount_xyz = (0.0, 0.0, 0.01)
    mount_rpy = (0.0, 0.0, 0.05)

    def updated_audit(*args, tools, trajectory_names, mdpg_mount_xyz_m, mdpg_mount_rpy_rad, **kwargs):
        assert tools == ("mdpg_1s1",)
        assert mdpg_mount_xyz_m == mount_xyz
        assert mdpg_mount_rpy_rad == mount_rpy
        check = {
            "whole_robot_lateral_y_min_mm": -50, "whole_robot_lateral_y_max_mm": 50,
            "minimum_model_z_mm": 500, "model_contact_steps_without_lower_obstacle": 0,
            "tool_mass_simulation_preflight": {"passed": True}, "model_clearance_passed": True,
        }
        return {"tools": {"mdpg_1s1": {"paths": dict.fromkeys(trajectory_names, check)}}}

    monkeypatch.setattr(front_real_batch, "audit_front_grippers", updated_audit)
    plan_path = prepare_front_real_batch(
        FRONT, None, tmp_path, tool="mdpg_1s1", profiles=front_real_batch.PROFILE_NAMES, repeats=1,
        corridor_y_min_mm=-500, corridor_y_max_mm=500, lower_obstacle_top_z_mm=400,
        mdpg_mount_xyz_m=mount_xyz, mdpg_mount_rpy_rad=mount_rpy,
        physical_tool_confirmed=None, other_obstacles_clear_confirmed=None,
        collection="mDPG", return_home_between_profiles=True)
    plan = json.loads(plan_path.read_text())
    assert plan["ready_for_supervised_trial"]
    assert Path(plan["model_audit"]) == plan_path.with_name("model_audit.json")
    home = load_trajectory(plan["files"][front_real_batch.HOME]["path"])
    assert validate_real_plan(home, "mdpg_1s1", supervised_trial=True)


@pytest.mark.parametrize(("collection", "tool", "speed", "duration"), [
    ("Bare", "none", 1.25, 11.2), ("Ag145", "ag145", 1.0, 14.0), ("mDPG", "mdpg_1s1", 1.4, 10.0),
    ("pilot", "mdpg_1s1", 1.4, 10.0), (None, "ag145", 1.0, 14.0),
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

    def audit_selected_tool(*args, tools, trajectory_names, trajectory_overrides, **kwargs):
        assert tools == (tool,)
        assert trajectory_names == (front_real_batch.SETUP, profile)
        assert set(trajectory_overrides) == ({profile} if speed != 1.0 else set())
        audited.update(trajectory_overrides)
        return {"tools": {tool: {"paths": {front_real_batch.SETUP: check, profile: check}}}}

    monkeypatch.setattr(front_real_batch, "audit_front_grippers", audit_selected_tool)

    def completed_runner(command, **kwargs):
        assert ("--operator-confirmed" in command) == (confirmation is True)
        assert command[command.index("--gripper-type") + 1] == tool
        name = command[command.index("--profile-name") + 1]
        skip_setup = collection is not None and name == front_real_batch.SETUP
        assert ("--skip-if-at-goal" in command) == skip_setup
        folder = Path(command[command.index("--output-dir") + 1])
        samples = folder / "f2_real_execution_stub_samples.jsonl"
        samples.write_text('{"real_rt": {}}\n', encoding="utf-8")
        record = folder / "f2_real_execution_stub.json"
        record.write_text(json.dumps({"result": "completed", "samples_file": str(samples),
                                      "motion_skipped": "already_at_goal" if skip_setup else None}), encoding="utf-8")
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
    manifest_path = run_prepared_real_batch(preflight, skip_setup_if_at_goal=collection is not None)
    assert manifest_path.parent == preflight.parent
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert manifest["result"] == "completed"
    assert manifest["f2_speed"] == report["f2_speed"]
    assert [segment["name"] for segment in manifest["segments"]] == [front_real_batch.SETUP, profile, profile]
    assert bool(manifest["segments"][0]["motion_skipped"]) == (collection is not None)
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
            "metadata", "robot_setup_photos", "pilot", "Bare", "Ag145", "mDPG",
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


def test_home_runs_only_the_model_checked_reverse_setup(tmp_path, monkeypatch):
    home, setup = front_real_batch.HOME, front_real_batch.SETUP
    setup_file = tmp_path / f"a0509_front_{setup}.json"
    setup_file.write_bytes((FRONT / setup_file.name).read_bytes())
    scene = tmp_path / "scene.xml"
    scene.write_text("<mujoco/>", encoding="utf-8")
    audit = {}

    def audit_home(*args, trajectory_names, trajectory_overrides, **kwargs):
        assert trajectory_names == (home,)
        audit.update(trajectory_overrides)
        check = {"whole_robot_lateral_y_min_mm": -50, "whole_robot_lateral_y_max_mm": 50,
                 "minimum_model_z_mm": 100, "model_contact_steps_without_lower_obstacle": 0,
                 "tool_mass_simulation_preflight": {"passed": True}, "model_clearance_passed": True}
        return {"tools": {"none": {"paths": {home: check}}}}

    monkeypatch.setattr(front_real_batch, "audit_front_grippers", audit_home)
    preflight = prepare_front_real_batch(
        tmp_path, scene, tmp_path / "session", tool="none", profiles=(home,), repeats=1,
        corridor_y_min_mm=-200, corridor_y_max_mm=200, lower_obstacle_top_z_mm=0,
        physical_tool_confirmed=None, other_obstacles_clear_confirmed=None, collection="Bare")
    report = json.loads(preflight.read_text(encoding="utf-8"))
    assert set(report["files"]) == {home}
    path = Path(report["files"][home]["path"])
    reverse = validate_real_plan(load_trajectory(path), "none", supervised_trial=True)
    assert load_trajectory(path).points == audit[home].points
    forward = resample_uniform(load_trajectory(setup_file))
    for back, ahead in zip(reverse, reversed(forward)):
        assert back.q_rad == pytest.approx(ahead.q_rad)
        assert back.dq_rad_s == pytest.approx(tuple(-v for v in ahead.dq_rad_s))
        assert back.ddq_rad_s2 == pytest.approx(ahead.ddq_rad_s2)

    home_deg = tuple(map(math.degrees, reverse[-1].q_rad))
    prepared_deg = tuple(map(math.degrees, reverse[0].q_rad))
    stationary = (0.0,) * 6
    assert not real_execute._motion_needed(reverse, home_deg, stationary, skip_if_at_goal=True)
    assert real_execute._motion_needed(reverse, prepared_deg, stationary, skip_if_at_goal=True)
    assert not real_execute._motion_needed(forward, prepared_deg, stationary, skip_if_at_goal=True)
    with pytest.raises(RuntimeError, match="differs from JSON start"):
        real_execute._motion_needed(reverse, (0.0,) * 6, stationary, skip_if_at_goal=True)
    with pytest.raises(RuntimeError, match="stationary"):
        real_execute._motion_needed(reverse, home_deg, (2.0,) * 6, skip_if_at_goal=True)

    def completed_runner(command, **kwargs):
        assert command[command.index("--profile-name") + 1] == home
        assert "--skip-if-at-goal" in command
        folder = Path(command[command.index("--output-dir") + 1])
        assert folder == preflight.parent / home
        (folder / "home_real_execution_stub.json").write_text('{"result":"completed"}', encoding="utf-8")
        return types.SimpleNamespace(poll=lambda: 0, returncode=0)

    monkeypatch.setattr(front_real_batch.subprocess, "Popen", completed_runner)
    manifest = json.loads(run_prepared_real_batch(preflight).read_text(encoding="utf-8"))
    assert [segment["name"] for segment in manifest["segments"]] == [home]


@pytest.mark.parametrize("contact_steps", [0, 1])
def test_home_from_measured_pose_checks_the_new_path(tmp_path, monkeypatch, contact_steps):
    packages = types.ModuleType("ament_index_python.packages")
    packages.get_package_share_directory = lambda package: str(FRONT.parents[2] / "doosan-robot2" / package)
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", packages)
    home = front_real_batch.HOME
    current_deg = (4.04, -31.94, 84.95, -4.04, 114.97, 45.06)
    setup = load_trajectory(FRONT / f"a0509_front_{front_real_batch.SETUP}.json")

    def audit_home(*args, trajectory_overrides, **kwargs):
        points = trajectory_overrides[home].points
        assert points[0].q_rad == pytest.approx(tuple(map(math.radians, current_deg)))
        assert points[-1].q_rad == setup.points[0].q_rad
        return {"tools": {"none": {"paths": {home: {
            "whole_robot_lateral_y_min_mm": -50, "whole_robot_lateral_y_max_mm": 50,
            "minimum_model_z_mm": 500, "model_contact_steps_without_lower_obstacle": contact_steps,
            "tool_mass_simulation_preflight": {"passed": True}, "model_clearance_passed": True,
        }}}}}

    monkeypatch.setattr(front_real_batch, "audit_front_grippers", audit_home)
    path = prepare_front_real_batch(
        FRONT, None, tmp_path, tool="none", profiles=(home,), repeats=1,
        corridor_y_min_mm=-300, corridor_y_max_mm=300, lower_obstacle_top_z_mm=400,
        physical_tool_confirmed=None, other_obstacles_clear_confirmed=None,
        collection="Bare", home_start_position_deg=current_deg)
    report = json.loads(path.read_text(encoding="utf-8"))
    if contact_steps:
        assert report["status"] == "blocked"
        assert report["model_checks"][home]["reasons"] == ["moving robot contacts model obstacle"]
        assert not report["files"]
    else:
        assert report["required_start_joint_deg"] == list(current_deg)
        trajectory = load_trajectory(report["files"][home]["path"])
        points = validate_real_plan(trajectory, "none", supervised_trial=True)
        assert real_execute._motion_needed(points, current_deg, (0.0,) * 6, skip_if_at_goal=True)


@pytest.mark.parametrize("abort_home", [False, True])
def test_all_profiles_return_home_before_the_next_profile(tmp_path, monkeypatch, abort_home):
    packages = types.ModuleType("ament_index_python.packages")
    packages.get_package_share_directory = lambda package: str(FRONT.parents[2] / "doosan-robot2" / package)
    monkeypatch.setitem(sys.modules, "ament_index_python.packages", packages)
    setup, home = front_real_batch.SETUP, front_real_batch.HOME
    f1, f2, f3, f4 = front_real_batch.PROFILE_NAMES
    plan_path = prepare_front_real_batch(
        FRONT, None, tmp_path, tool="none", profiles=(f1, f2, f3, f4), repeats=2,
        corridor_y_min_mm=-300, corridor_y_max_mm=300, lower_obstacle_top_z_mm=400,
        physical_tool_confirmed=None, other_obstacles_clear_confirmed=None,
        collection="Bare", return_home_between_profiles=True)
    plan = json.loads(plan_path.read_text())
    assert plan["model_checks"][home]["passed"]
    forward = load_trajectory(plan["files"][setup]["path"])
    backward = load_trajectory(plan["files"][home]["path"])
    assert backward.points[0].q_rad == forward.points[-1].q_rad
    assert backward.points[-1].q_rad == forward.points[0].q_rad

    calls = []

    def runner(command, **kwargs):
        name = command[command.index("--profile-name") + 1]
        repeat = int(command[command.index("--repeat-index") + 1])
        directory = Path(command[command.index("--output-dir") + 1])
        assert ("--skip-if-at-goal" in command) == (not calls or name == home)
        calls.append((name, repeat, directory))
        aborted = abort_home and name == home
        summary = {"result": "aborted", "reason": "Home position was not confirmed"} if aborted else {
            "result": "completed"
        }
        (directory / "test_real_execution_stub.json").write_text(json.dumps(summary))
        status = 2 if aborted else 0
        return types.SimpleNamespace(poll=lambda: status, returncode=status)

    monkeypatch.setattr(front_real_batch.subprocess, "Popen", runner)
    expected = [
        (setup, 0), (f1, 1), (f1, 2), (home, 0),
        (setup, 0), (f2, 1), (f2, 2), (home, 0),
        (setup, 0), (f3, 1), (f3, 2), (home, 0),
        (setup, 0), (f4, 1), (f4, 2),
    ]
    if abort_home:
        with pytest.raises(RuntimeError, match="Home position was not confirmed"):
            run_prepared_real_batch(plan_path, skip_setup_if_at_goal=True)
        expected = expected[:4]
    else:
        run_prepared_real_batch(plan_path, skip_setup_if_at_goal=True)

    assert [(name, repeat) for name, repeat, _ in calls] == expected
    assert len({directory for _, _, directory in calls}) == len(expected)
    for name, repeat, directory in calls:
        if repeat:
            assert directory.parents[2] == tmp_path / "Bare"
        else:
            assert directory.parent == plan_path.parent / "transitions"
    manifest = json.loads((plan_path.parent / "manifest.json").read_text())
    assert manifest["return_home_between_profiles"] is True
    assert manifest["result"] == ("aborted" if abort_home else "completed")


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
