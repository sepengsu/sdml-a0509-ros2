"""Prepare and run a supervised real A0509 front-path data collection batch.

Preparation is offline and records measured workspace inputs. Motion happens
only in ``run_prepared_real_batch`` after a separate operator action. Each
segment uses the existing guarded real_execute process and records RT data.
"""

from __future__ import annotations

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
from .real_execute import validate_real_setpoint_limits
from .trajectory import GRIPPER_TYPES, Point, Trajectory, load_trajectory, resample_uniform


SETUP = "setup_10cm"
F2_PROFILE = "f2_medium_forward"
F2_SPEED_SCALES = (1.0, 1.25, 1.4)
LATERAL_MARGIN_MM = 20.0
LOWER_MARGIN_MM = 30.0
REAL_BLOCKS = ("block_01", "block_02", "block_03")
REAL_COLLECTIONS = (*REAL_BLOCKS, "pilot")
PROFILE_FOLDERS = {name: f"F{index}" for index, name in enumerate(PROFILE_NAMES, 1)}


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


def prepare_front_real_batch(source_dir: Path, arm_scene: Path, output_dir: Path, *,
                             tool: str, profiles: tuple[str, ...], repeats: int,
                             corridor_y_min_mm: float, corridor_y_max_mm: float,
                             lower_obstacle_top_z_mm: float,
                             mdpg_mount_xyz_m=(0.0, 0.0, 0.0),
                             mdpg_mount_rpy_rad=(0.0, 0.0, 0.0),
                             physical_tool_confirmed: bool | None = False,
                             other_obstacles_clear_confirmed: bool | None = False,
                             collection: str | None = None,
                             f2_speed_scale: float = 1.0) -> Path:
    """Check the modeled path and record any explicit operator confirmations.

    Both confirmations are None for the GUI flow without a separate prompt.
    """
    if collection is not None and collection not in REAL_COLLECTIONS:
        raise ValueError("select a Real collection block or pilot")
    if tool not in GRIPPER_TYPES:
        raise ValueError("select Bare, AG145, or mDPG")
    if not profiles or len(set(profiles)) != len(profiles) or any(p not in PROFILE_NAMES for p in profiles):
        raise ValueError("select one or more distinct F1-F4 profiles")
    if isinstance(f2_speed_scale, bool) or f2_speed_scale not in F2_SPEED_SCALES:
        raise ValueError("select F2 speed 1.00, 1.25, or 1.40")
    if not isinstance(repeats, int) or isinstance(repeats, bool) or not 1 <= repeats <= 10:
        raise ValueError("repeats must be 1..10; start with one")
    values = (corridor_y_min_mm, corridor_y_max_mm, lower_obstacle_top_z_mm,
              *mdpg_mount_xyz_m, *mdpg_mount_rpy_rad)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("workspace and mount values must be finite numbers")
    if not 0 < corridor_y_max_mm - corridor_y_min_mm <= 400:
        raise ValueError("measured lateral corridor must be at most 400 mm")
    source_dir, arm_scene = Path(source_dir).resolve(), Path(arm_scene).resolve()
    if not arm_scene.is_file():
        raise FileNotFoundError(arm_scene)
    sources = {name: source_dir / f"a0509_front_{name}.json" for name in (SETUP, *profiles)}
    for source in sources.values():
        if not source.is_file():
            raise FileNotFoundError(source)
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%fZ")
    session_dir = Path(output_dir).expanduser().resolve()
    report_dir = session_dir
    if collection is not None:
        report_dir = initialize_real_session(session_dir) / "metadata"
    run_dir = report_dir / f"front_real_trial_{stamp}"
    run_dir.mkdir(parents=True)
    report_path = run_dir / "preflight.json"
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
    report["required_start_joint_deg"] = [
        round(math.degrees(value), 3) for value in
        load_trajectory(sources[SETUP]).points[0].q_rad
    ]
    _write_json(report_path, report)
    try:
        overrides = {}
        if F2_PROFILE in sources:
            f2 = load_trajectory(sources[F2_PROFILE])
            applied_scale = 1.0
            if f2_speed_scale != 1.0:
                f2, applied_scale = _retime_f2(f2, f2_speed_scale)
                overrides[F2_PROFILE] = f2
            report["f2_speed"] = {"requested_scale": f2_speed_scale,
                                  "applied_scale": applied_scale, "duration_s": f2.duration_s}
        audit = audit_front_grippers(
            source_dir, run_dir / "models",
            arm_scene=arm_scene,
            lower_obstacle_top_z_mm=lower_obstacle_top_z_mm,
            planning_margin_mm=LOWER_MARGIN_MM,
            corridor_y_min_mm=corridor_y_min_mm,
            corridor_y_max_mm=corridor_y_max_mm,
            mdpg_mount_xyz_m=mdpg_mount_xyz_m,
            mdpg_mount_rpy_rad=mdpg_mount_rpy_rad,
            tools=(tool,), trajectory_overrides=overrides)
        _write_json(run_dir / "model_audit.json", audit)
        report["model_audit"] = str(run_dir / "model_audit.json")
        selected = audit["tools"][tool]["paths"]
        for name in (SETUP, *profiles):
            item = selected[name]
            low = item["whole_robot_lateral_y_min_mm"]
            high = item["whole_robot_lateral_y_max_mm"]
            reasons = []
            if item["model_contact_steps_without_lower_obstacle"]:
                reasons.append("moving robot contacts model obstacle")
            if not item["tool_mass_simulation_preflight"]["passed"]:
                reasons.append("model tracking or torque preflight failed")
            if item["model_clearance_passed"] is not True:
                reasons.append("lower obstacle clearance under 30 mm")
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
                data = json.loads(source.read_text(encoding="utf-8"))
                filename = source.name
                if name == F2_PROFILE:
                    data["speed_scale"] = report["f2_speed"]["applied_scale"]
                if name in overrides:
                    speed_tag = f"{f2_speed_scale:.2f}".replace(".", "p") + "x"
                    filename = f"{source.stem}_{speed_tag}{source.suffix}"
                    data["name"] = f"{overrides[name].name}_{speed_tag}"
                    data["points"] = [asdict(point) for point in overrides[name].points]
                data.update({
                    "gripper_type": tool,
                    "execution_scope": "supervised_real_trial",
                    "real_motion_validated": False,
                    "physical_preflight_report": str(report_path),
                    "source_sha256": _sha(source),
                })
                target = input_dir / filename
                _write_json(target, data)
                load_trajectory(target)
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
                            stop_requested=None, progress=None) -> Path:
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
        if collection not in REAL_COLLECTIONS or (session_dir / "metadata").resolve() != run_dir.parent:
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
    segments = [(SETUP, 0)] + [(p, repeat_index)
                               for p in report["profiles"]
                               for repeat_index in range(1, report["repeats_per_profile"] + 1)]
    _write_json(manifest_path, manifest, mode="x" if collection is not None else "w")
    try:
        profile_dirs = {}
        if collection is not None:
            collection_dir = session_dir / collection
            for name in report["profiles"]:
                profile_dir = collection_dir / PROFILE_FOLDERS[name] / run_dir.name
                profile_dir.mkdir(parents=True)
                profile_dirs[name] = profile_dir
        for index, (name, repeat_index) in enumerate(segments):
            if stop_requested is not None and stop_requested():
                raise RuntimeError("operator stopped real batch")
            if collection is None:
                segment_dir = run_dir / "data" / f"{index:02d}_{name}"
            elif name == SETUP:
                segment_dir = run_dir / SETUP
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
            if (report.get("physical_tool_confirmed_by_operator") is True and
                    report.get("other_obstacles_clear_confirmed_by_operator") is True):
                command.append("--operator-confirmed")
            environment = os.environ.copy()
            environment["ROS_DOMAIN_ID"] = str(real_domain_id)
            if progress is not None:
                progress({"event": "segment_start", "name": name,
                          "repeat_index": repeat_index,
                          "index": index + 1, "total": len(segments)})
            with (segment_dir / "runner.log").open("w", encoding="utf-8") as log:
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
            entry = {"name": name, "repeat_index": repeat_index,
                     "index": index + 1, "exit_code": process.returncode,
                     "output_dir": str(segment_dir),
                     "record_file": str(records[-1]) if records else None,
                     "samples_file": record.get("samples_file") if record else None,
                     "result": record.get("result") if record else "no_record"}
            manifest["segments"].append(entry)
            _write_json(manifest_path, manifest)
            if progress is not None:
                progress({"event": "segment_done", **entry, "total": len(segments)})
            if process.returncode != 0 or record is None or record.get("result") != "completed":
                raise RuntimeError(f"real segment {name} failed; inspect {segment_dir / 'runner.log'}")
        manifest["result"] = "completed"
    except Exception as error:
        manifest["result"] = "aborted"
        manifest["reason"] = str(error)
        raise
    finally:
        manifest["ended_utc"] = datetime.now(timezone.utc).isoformat()
        _write_json(manifest_path, manifest)
    return manifest_path
