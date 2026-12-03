"""Prepare and run a supervised real A0509 front-path data collection batch.

Preparation is offline and records measured workspace inputs. Motion happens
only in ``run_prepared_real_batch`` after a separate operator action. Each
segment uses the existing guarded real_execute process and records RT data.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import asdict, replace
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from .front_gripper_audit import audit_front_grippers
from .front_trajectory import HZ, PROFILE_NAMES
from .real_execute import POSE_TOLERANCE_RAD, validate_real_setpoint_limits
from .trajectory import GRIPPER_TYPES, Point, Trajectory, _six, load_trajectory, resample_uniform


SETUP = "setup_10cm"
HOME = "return_home"
F2_PROFILE = "f2_medium_forward"
F2_SPEED_SCALES = (1.0, 1.25, 1.4)
LATERAL_MARGIN_MM = 20.0
LOWER_MARGIN_MM = 30.0
TOOL_COLLECTIONS = {"none": "Bare", "ag145": "Ag145", "mdpg_1s1": "mDPG"}
REAL_BLOCKS = tuple(TOOL_COLLECTIONS.values())
LEGACY_REAL_BLOCKS = ("block_01", "block_02", "block_03")
PROFILE_FOLDERS = {name: f"F{index}" for index, name in enumerate(PROFILE_NAMES, 1)}
SAVED_MODEL_FILE = "a0509_front_real_limits.json"


def initialize_real_session(output_dir: Path) -> Path:
    session_dir = output_dir.expanduser().resolve()
    for name in ("metadata", "robot_setup_photos", "pilot", "additional_J1", "static_postures", "rosbag"):
        (session_dir / name).mkdir(parents=True, exist_ok=True)
    for block in REAL_BLOCKS:
        for profile in PROFILE_FOLDERS.values():
            (session_dir / block / profile).mkdir(parents=True, exist_ok=True)
    return session_dir


def _write_json(path: Path, value: dict, *, mode: str = "w") -> None:
    data = json.dumps(value, indent=2, allow_nan=False) + "\n"
    with path.open(mode, encoding="utf-8") as stream:
        stream.write(data)


def _sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _retime_f2(trajectory: Trajectory, requested_scale: float) -> tuple[Trajectory, float]:
    start_s = trajectory.points[0].time_s
    original_duration = trajectory.duration_s - start_s
    # Round up to the 100 Hz grid so a custom F2 is never sped up past the selected rate.
    ticks = max(1, math.ceil(original_duration * HZ / requested_scale - 1e-9))
    duration = ticks / HZ
    applied_scale = original_duration / duration
    points = tuple(
        Point((point.time_s - start_s) / original_duration * duration,
              point.q_rad,
              tuple(value * applied_scale for value in point.dq_rad_s),
              tuple(value * applied_scale**2 for value in point.ddq_rad_s2))
        for point in trajectory.points
    )
    samples = resample_uniform(replace(trajectory, points=points), HZ)
    validate_real_setpoint_limits(samples)
    return replace(trajectory, points=samples, samples=samples), applied_scale


def _reverse_setup(trajectory: Trajectory) -> Trajectory:
    points = tuple(
        Point(index / HZ, point.q_rad, tuple(-value for value in point.dq_rad_s), point.ddq_rad_s2)
        for index, point in enumerate(reversed(resample_uniform(trajectory, HZ)))
    )
    validate_real_setpoint_limits(points)
    return replace(trajectory, name=HOME, points=points, samples=points)


def _home_path(setup: Trajectory, current_deg: Sequence[float] | None) -> tuple[Trajectory, bool]:
    if current_deg is None:
        return _reverse_setup(setup), False
    current = tuple(map(math.radians, _six(tuple(current_deg), "real Home start")))
    home, ready = setup.points[0], setup.points[-1]
    if any(max(abs(q - ref) for q, ref in zip(current, point.q_rad)) <= POSE_TOLERANCE_RAD
           for point in (home, ready)):
        return _reverse_setup(setup), False
    rest = (0.0,) * 6
    start = Point(0.0, current, rest, rest)
    goal = replace(home, time_s=setup.duration_s)
    samples = resample_uniform(replace(setup, points=(start, goal)), HZ)
    validate_real_setpoint_limits(samples)
    return replace(setup, name=HOME, points=samples, samples=samples), True


def batch_segments(profiles: Sequence[str], repeats: int, *,
                   return_home_between_profiles: bool = False) -> list[tuple[str, int]]:
    if tuple(profiles) == (HOME,):
        return [(HOME, 0)]
    segments = [(SETUP, 0)]
    for index, name in enumerate(profiles):
        if index and return_home_between_profiles:
            segments.extend(((HOME, 0), (SETUP, 0)))
        segments.extend((name, repeat) for repeat in range(1, repeats + 1))
    return segments


def _saved_model_paths(source_dir: Path, sources: dict[str, Path], tool: str, f2_speed: float,
                       mount_xyz, mount_rpy, table_z_mm: float) -> tuple[Path, Path, dict, bool]:
    from ament_index_python.packages import get_package_share_directory

    path = source_dir / SAVED_MODEL_FILE
    if not path.is_file():
        raise ValueError("이 궤적 폴더에 저장된 경로 범위가 없습니다. 기본 F1~F4 폴더를 선택하세요.")
    saved = json.loads(path.read_text(encoding="utf-8"))
    scene = Path(get_package_share_directory("dsr_description2")) / "mujoco_models/a0509/scene.xml"
    if _sha(scene) != saved["reference_model_sha256"]:
        raise ValueError("기준 A0509 모델이 저장된 경로 범위와 다릅니다.")
    mount_matches = (tool != "mdpg_1s1" or
                     (list(mount_xyz) == saved["mdpg_mount_xyz_m"] and
                      list(mount_rpy) == saved["mdpg_mount_rpy_rad"]))
    tool_paths = saved["tools"][tool]
    selected = {}
    for name, source in sources.items():
        source_key = SETUP if name == HOME else name
        if _sha(source) != saved["source_sha256"][source_key]:
            raise ValueError(f"{name} 파일이 저장된 경로 범위의 궤적과 다릅니다.")
        key = f"{name}@{f2_speed:g}" if name == F2_PROFILE and f2_speed != 1.0 else name
        item = tool_paths[key]
        # Expand the reported bounds by one unit of the model audit's 0.01 mm rounding.
        low, high = item["model_y_mm"]
        minimum_z = item["minimum_model_z_mm"] - 0.01
        selected[name] = {
            "source_sha256": saved["source_sha256"][source_key],
            "whole_robot_lateral_y_min_mm": round(low - 0.01, 2),
            "whole_robot_lateral_y_max_mm": round(high + 0.01, 2),
            "minimum_model_z_mm": round(minimum_z, 2),
            "model_contact_steps_without_lower_obstacle": item["model_contact_steps"],
            "model_clearance_passed": minimum_z >= table_z_mm + LOWER_MARGIN_MM,
            "tool_mass_simulation_preflight": {"passed": item["tracking_passed"]},
        }
    return scene, path, selected, mount_matches


def prepare_front_real_batch(source_dir: Path, arm_scene: Path | None, output_dir: Path, *,
                             tool: str, profiles: tuple[str, ...], repeats: int,
                             corridor_y_min_mm: float, corridor_y_max_mm: float,
                             lower_obstacle_top_z_mm: float,
                             mdpg_mount_xyz_m=(0.0, 0.0, 0.0),
                             mdpg_mount_rpy_rad=(0.0, 0.0, 0.0),
                             physical_tool_confirmed: bool | None = False,
                             other_obstacles_clear_confirmed: bool | None = False,
                             collection: str | None = None,
                             f2_speed_scale: float = 1.0,
                             home_start_position_deg: Sequence[float] | None = None,
                             return_home_between_profiles: bool = False) -> Path:
    """Prepare the selected path using stored bounds or an explicitly supplied scene.

    Both confirmations are None for the GUI flow without a separate prompt.
    A measured Home start outside the saved endpoints gets its own model audit.
    """
    if tool not in GRIPPER_TYPES:
        raise ValueError("select Bare, AG145, or mDPG")
    if collection is not None and collection not in (TOOL_COLLECTIONS[tool], "pilot"):
        raise ValueError("Real collection must match the selected tool or be pilot")
    home_only = profiles == (HOME,)
    if home_start_position_deg is not None and not home_only:
        raise ValueError("a measured start is only supported for Home")
    if not home_only and (not profiles or len(set(profiles)) != len(profiles)
                          or any(p not in PROFILE_NAMES for p in profiles)):
        raise ValueError("select Home or one or more distinct F1-F4 profiles")
    if isinstance(f2_speed_scale, bool) or f2_speed_scale not in F2_SPEED_SCALES:
        raise ValueError("select F2 speed 1.00, 1.25, or 1.40")
    if not isinstance(repeats, int) or isinstance(repeats, bool) or not 1 <= repeats <= 10:
        raise ValueError("repeats must be 1..10; start with one")
    values = (corridor_y_min_mm, corridor_y_max_mm, lower_obstacle_top_z_mm,
              *mdpg_mount_xyz_m, *mdpg_mount_rpy_rad)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("workspace and mount values must be finite numbers")
    if corridor_y_min_mm >= corridor_y_max_mm:
        raise ValueError("Y 최대값은 Y 최소값보다 커야 합니다.")
    use_saved_model = arm_scene is None
    source_dir = Path(source_dir).resolve()
    if home_only:
        sources = {HOME: source_dir / f"a0509_front_{SETUP}.json"}
    else:
        sources = {name: source_dir / f"a0509_front_{name}.json" for name in (SETUP, *profiles)}
        if return_home_between_profiles:
            sources[HOME] = sources[SETUP]
    for source in sources.values():
        if not source.is_file():
            raise FileNotFoundError(source)
    if use_saved_model:
        arm_scene, saved_model_path, saved_checks, mount_matches = _saved_model_paths(
            source_dir, sources, tool, f2_speed_scale, mdpg_mount_xyz_m, mdpg_mount_rpy_rad,
            lower_obstacle_top_z_mm)
    else:
        arm_scene = Path(arm_scene).resolve()
        if not arm_scene.is_file():
            raise FileNotFoundError(arm_scene)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    session_dir = Path(output_dir).expanduser().resolve()
    report_dir = session_dir
    if collection is not None:
        report_dir = initialize_real_session(session_dir) / "metadata"
    run_dir = report_dir / f"front_real_trial_{stamp}"
    run_dir.mkdir(parents=True)
    report_path = run_dir / ("run_plan.json" if use_saved_model else "preflight.json")
    report = {
        "experiment_id": run_dir.name,
        "mode": "real_supervised_trial", "tool": tool,
        "profiles": list(profiles), "repeats_per_profile": repeats,
        "source_dir": str(source_dir), "arm_scene": str(arm_scene),
        "arm_scene_sha256": _sha(arm_scene),
        "corridor_y_mm": [corridor_y_min_mm, corridor_y_max_mm],
        "lower_obstacle_top_z_mm": lower_obstacle_top_z_mm,
        "lateral_margin_each_side_mm": LATERAL_MARGIN_MM,
        "lower_margin_mm": LOWER_MARGIN_MM,
        "mdpg_mount_xyz_m": list(mdpg_mount_xyz_m),
        "mdpg_mount_rpy_rad": list(mdpg_mount_rpy_rad),
        "physical_tool_confirmed_by_operator": physical_tool_confirmed,
        "other_obstacles_clear_confirmed_by_operator": other_obstacles_clear_confirmed,
        "model_checks": {}, "files": {},
        "ready_for_supervised_trial": False,
        "status": "preparing",
        "started_utc": datetime.now(timezone.utc).isoformat(),
    }
    if collection is not None:
        report["session_dir"] = str(session_dir)
        report["collection"] = collection
    if return_home_between_profiles:
        report["return_home_between_profiles"] = True
    first_path = HOME if home_only else SETUP
    first_trajectory = load_trajectory(sources[first_path])
    live_home = False
    if home_only:
        first_trajectory, live_home = _home_path(first_trajectory, home_start_position_deg)
    report["required_start_joint_deg"] = [round(math.degrees(value), 3)
                                          for value in first_trajectory.points[0].q_rad]
    _write_json(report_path, report)
    try:
        overrides = {HOME: first_trajectory} if home_only else {}
        if not home_only and HOME in sources:
            overrides[HOME] = _reverse_setup(first_trajectory)
        if F2_PROFILE in sources:
            f2 = load_trajectory(sources[F2_PROFILE])
            applied_scale = 1.0
            if f2_speed_scale != 1.0:
                f2, applied_scale = _retime_f2(f2, f2_speed_scale)
                overrides[F2_PROFILE] = f2
            report["f2_speed"] = {"requested_scale": f2_speed_scale,
                                  "applied_scale": applied_scale, "duration_s": f2.duration_s}
        if use_saved_model and mount_matches and not live_home:
            selected = saved_checks
            report["model_audit"] = str(saved_model_path)
            report["model_audit_sha256"] = _sha(saved_model_path)
        else:
            audit = audit_front_grippers(
                source_dir, run_dir / "models",
                arm_scene=arm_scene,
                lower_obstacle_top_z_mm=lower_obstacle_top_z_mm,
                planning_margin_mm=LOWER_MARGIN_MM,
                corridor_y_min_mm=corridor_y_min_mm,
                corridor_y_max_mm=corridor_y_max_mm,
                mdpg_mount_xyz_m=mdpg_mount_xyz_m,
                mdpg_mount_rpy_rad=mdpg_mount_rpy_rad,
                tools=(tool,), trajectory_names=tuple(sources), trajectory_overrides=overrides)
            audit_path = run_dir / "model_audit.json"
            _write_json(audit_path, audit)
            report["model_audit"] = str(audit_path)
            report["model_audit_sha256"] = _sha(audit_path)
            selected = audit["tools"][tool]["paths"]
        for name in sources:
            item = selected[name]
            low = item["whole_robot_lateral_y_min_mm"]
            high = item["whole_robot_lateral_y_max_mm"]
            reasons = []
            if item["model_contact_steps_without_lower_obstacle"]:
                reasons.append("moving robot contacts model obstacle")
            if not item["tool_mass_simulation_preflight"]["passed"]:
                reason = (f"{f2_speed_scale:.2f}×에서 모델 추종 또는 토크 한계 초과" if name == F2_PROFILE else
                          "model tracking or torque preflight failed")
                reasons.append(reason)
            if item["model_clearance_passed"] is not True:
                clearance = item["minimum_model_z_mm"] - lower_obstacle_top_z_mm
                reasons.append(f"작업대 여유 {clearance:.2f} mm (필요 {LOWER_MARGIN_MM:g} mm)")
            if low < corridor_y_min_mm + LATERAL_MARGIN_MM or high > corridor_y_max_mm - LATERAL_MARGIN_MM:
                reasons.append("moving arm/tool does not fit measured Y corridor with 20 mm side margins")
            report["model_checks"][name] = {
                "model_y_mm": [low, high],
                "minimum_model_z_mm": item["minimum_model_z_mm"],
                "model_contact_steps": item["model_contact_steps_without_lower_obstacle"],
                "passed": not reasons, "reasons": reasons,
            }
        if physical_tool_confirmed is not None or other_obstacles_clear_confirmed is not None:
            if not physical_tool_confirmed:
                report["operator_blocker"] = "physical tool and adapter not confirmed"
            elif not other_obstacles_clear_confirmed:
                report["operator_blocker"] = "other obstacles not confirmed clear"
        report["ready_for_supervised_trial"] = (
            all(item["passed"] for item in report["model_checks"].values()) and
            "operator_blocker" not in report)
        if report["ready_for_supervised_trial"]:
            input_dir = run_dir / "inputs"
            input_dir.mkdir()
            for name, source in sources.items():
                source_bytes = source.read_bytes()
                source_sha = hashlib.sha256(source_bytes).hexdigest()
                if use_saved_model and source_sha != saved_checks[name]["source_sha256"]:
                    raise ValueError(f"{name} 파일이 실행 준비 중 변경됐습니다.")
                data = json.loads(source_bytes)
                filename = source.name
                if name == F2_PROFILE:
                    data["speed_scale"] = report["f2_speed"]["applied_scale"]
                if name == HOME:
                    filename = f"a0509_front_{HOME}.json"
                    description = ("Return to the experiment Home from the measured joint pose" if live_home else
                                   "Return to the experiment Home along the reversed setup path")
                    data.update({"name": HOME, "trajectory_role": HOME,
                                 "description": description})
                elif name in overrides:
                    speed_tag = f"{f2_speed_scale:.2f}".replace(".", "p") + "x"
                    filename = f"{source.stem}_{speed_tag}{source.suffix}"
                    data["name"] = f"{overrides[name].name}_{speed_tag}"
                if name in overrides:
                    data["points"] = [asdict(point) for point in overrides[name].points]
                data.update({
                    "gripper_type": tool,
                    "execution_scope": "supervised_real_trial",
                    "real_motion_validated": False,
                    "physical_preflight_report": str(report_path),
                    "source_sha256": source_sha,
                })
                target = input_dir / filename
                _write_json(target, data)
                prepared = load_trajectory(target)
                if return_home_between_profiles and name in PROFILE_NAMES:
                    ready = first_trajectory.points[-1].q_rad
                    if any(abs(q - expected) > 1e-6
                           for point in (prepared.points[0], prepared.points[-1])
                           for q, expected in zip(point.q_rad, ready)):
                        raise ValueError(f"{name} must start and finish at the preparation pose for Home transitions")
                report["files"][name] = {"path": str(target), "sha256": _sha(target)}
        report["status"] = "ready_for_supervised_trial" if report["ready_for_supervised_trial"] else "blocked"
    except Exception as error:
        report["status"] = "error"
        report["reason"] = str(error)
        raise
    finally:
        report["finished_utc"] = datetime.now(timezone.utc).isoformat()
        _write_json(report_path, report)
    return report_path


def run_prepared_real_batch(report_path: Path, *, real_domain_id: int = 0,
                            stop_requested=None, progress=None, skip_setup_if_at_goal: bool = False) -> Path:
    report_path = Path(report_path).resolve()
    report = json.loads(report_path.read_text(encoding="utf-8"))
    if report.get("status") != "ready_for_supervised_trial" or not report.get("ready_for_supervised_trial"):
        raise ValueError("physical preflight has not passed")
    if _sha(Path(report["arm_scene"])) != report["arm_scene_sha256"]:
        raise ValueError("collision scene changed after physical preflight")
    for entry in report["files"].values():
        if _sha(Path(entry["path"])) != entry["sha256"]:
            raise ValueError("prepared trajectory changed after preflight")
    run_dir = report_path.parent
    collection = report.get("collection")
    if collection is not None:
        session_dir = Path(report["session_dir"])
        allowed_collections = (TOOL_COLLECTIONS.get(report["tool"]), "pilot", *LEGACY_REAL_BLOCKS)
        if collection not in allowed_collections or (session_dir / "metadata").resolve() != run_dir.parent:
            raise ValueError("invalid Real collection in preflight report")
    manifest_path = run_dir / "manifest.json"
    manifest = {
        "experiment_id": report["experiment_id"],
        "mode": "real_supervised_trial", "tool": report["tool"],
        "preflight_file": str(report_path),
        "segments": [], "result": "running",
        "started_utc": datetime.now(timezone.utc).isoformat(),
    }
    if collection is not None:
        manifest["session_dir"] = str(session_dir)
        manifest["collection"] = collection
    if "f2_speed" in report:
        manifest["f2_speed"] = report["f2_speed"]
    return_home_between_profiles = report.get("return_home_between_profiles", False)
    segments = batch_segments(report["profiles"], report["repeats_per_profile"],
                              return_home_between_profiles=return_home_between_profiles)
    if return_home_between_profiles:
        if any(name not in report["files"] for name, _ in segments):
            raise ValueError("the prepared batch is missing a trajectory for a Home transition")
        manifest["return_home_between_profiles"] = True
    _write_json(manifest_path, manifest, mode="x" if collection is not None else "w")
    try:
        profile_dirs = {}
        if collection is not None:
            collection_dir = session_dir / collection
            for name in report["profiles"]:
                if name == HOME:
                    continue
                profile_dir = collection_dir / PROFILE_FOLDERS[name] / run_dir.name
                profile_dir.mkdir(parents=True)
                profile_dirs[name] = profile_dir
        for index, (name, repeat_index) in enumerate(segments):
            if stop_requested is not None and stop_requested():
                raise RuntimeError("operator stopped real batch")
            if collection is None:
                segment_dir = run_dir / "data" / f"{index:02d}_{name}"
            elif name in (SETUP, HOME):
                segment_dir = (run_dir / "transitions" / f"{index + 1:02d}_{name}"
                               if return_home_between_profiles else run_dir / name)
            else:
                segment_dir = profile_dirs[name] / f"repeat_{repeat_index:02d}"
            segment_dir.mkdir(parents=True)
            command = [sys.executable, "-m", "sim_real_gap_getting.real_execute",
                       "--trajectory", report["files"][name]["path"],
                       "--gripper-type", report["tool"],
                       "--output-dir", str(segment_dir),
                       "--experiment-id", report["experiment_id"],
                       "--profile-name", name,
                       "--repeat-index", str(repeat_index), "--supervised-trial"]
            if name == HOME or (index == 0 and name == SETUP and skip_setup_if_at_goal):
                command.append("--skip-if-at-goal")
            if (report.get("physical_tool_confirmed_by_operator") is True and
                    report.get("other_obstacles_clear_confirmed_by_operator") is True):
                command.append("--operator-confirmed")
            environment = os.environ.copy()
            environment["ROS_DOMAIN_ID"] = str(real_domain_id)
            if progress is not None:
                progress({"event": "segment_start", "name": name,
                          "repeat_index": repeat_index,
                          "index": index + 1, "total": len(segments)})
            log_path = segment_dir / "runner.log"
            with log_path.open("w", encoding="utf-8") as log:
                process = subprocess.Popen(command, env=environment, stdout=log,
                                           stderr=subprocess.STDOUT)
                signalled = False
                while process.poll() is None:
                    if stop_requested is not None and stop_requested() and not signalled:
                        process.send_signal(signal.SIGINT)
                        signalled = True
                    time.sleep(0.1)
            records = sorted(segment_dir.glob("*_real_execution_*.json"))
            record = json.loads(records[-1].read_text(encoding="utf-8")) if records else None
            failed = process.returncode != 0 or record is None or record.get("result") != "completed"
            reason = (record.get("reason") or record.get("rt_restore_error")) if record else None
            if failed and not reason:
                prefix = "Real execution failed: "
                reason = next((line.removeprefix(prefix) for line in reversed(log_path.read_text(
                    encoding="utf-8", errors="replace").splitlines()) if line.startswith(prefix)), None)
            entry = {"name": name, "repeat_index": repeat_index,
                     "index": index + 1, "exit_code": process.returncode,
                     "output_dir": str(segment_dir),
                     "record_file": str(records[-1]) if records else None,
                     "samples_file": record.get("samples_file") if record else None,
                     "control_mode": record.get("control_mode") if record else None,
                     "command_topic": record.get("command_topic") if record else None,
                     "motion_skipped": record.get("motion_skipped") if record else None,
                     "result": record.get("result") if record else "no_record",
                     "reason": reason}
            manifest["segments"].append(entry)
            _write_json(manifest_path, manifest)
            if progress is not None:
                progress({"event": "segment_done", **entry, "total": len(segments)})
            if failed:
                message = reason or "real segment failed"
                raise RuntimeError(f"{name}: {message} · {log_path}")
        manifest["result"] = "completed"
    except Exception as error:
        manifest["result"] = "aborted"
        manifest["reason"] = str(error)
        raise
    finally:
        manifest["ended_utc"] = datetime.now(timezone.utc).isoformat()
        _write_json(manifest_path, manifest)
    return manifest_path
