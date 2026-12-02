"""Experiment 4: frozen Wide16 trajectories with an unseen TCC1 assembly.

The original grid collector owns the controller, integration, recorder and bags.
This module adds validation, immutable attempts, provenance and resumable jobs.
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import csv
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from . import grid_simulation as grid
from .ag145_model import build_ag145_scene, source_paths
from .dataset_exporter import DYNAMICS_COLUMNS, TRAJECTORY_COLUMNS
from .dynamics10_safety import POSITION_LIMITS, VELOCITY_LIMITS, ACCELERATION_LIMITS
from .payload_model import attach_payload, load_payload_spec
from .tcc1_conditions import TCC1_CONDITIONS
from .wide16_trajectory import generate_wide, SPLITS
from mdpg_1s1_description.model import build_mdpg_scene
from tcc1_tool_changer_description.model import write_scene, _standalone_tree, load_configuration

ROOT = Path(__file__).resolve().parents[3]
PAYLOAD = ROOT / "src/a0509_dynamics_experiment/config/payload_conditions.json"
CONFIG = ROOT / "src/tcc1_tool_changer_description/config/tcc1_parameters.yaml"
NAME = "Unseen End-effector Configuration Adaptation"
ROWS = 45201
TORQUE_ATOL = 1e-6
BASELINE_ATOL = 2e-3  # Archived states and labels are float32.
NEW_CONDITIONS = tuple((name, *value) for name, value in TCC1_CONDITIONS.items())
BASE_FOR_NEW = dict(zip(TCC1_CONDITIONS, (c for c, _, _ in grid.CONDITIONS)))


def sha256(path):
    value = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            value.update(block)
    return value.hexdigest()


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".partial")
    temporary.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
                         encoding="utf-8")
    temporary.replace(path)


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def conditions(include_baseline):
    return (*grid.CONDITIONS, *NEW_CONDITIONS) if include_baseline else NEW_CONDITIONS


def safe_output(output, reference):
    output, reference = output.resolve(), reference.resolve()
    if output == reference or output.is_relative_to(reference) or reference.is_relative_to(output):
        raise ValueError("Experiment output and the immutable reference must be disjoint")
    return output, reference


@contextmanager
def run_lock(output):
    """OS lock releases on interruption; a retained lock file is never stale."""
    path = output / "collection.lock"
    with path.open("a+b") as stream:
        if os.name == "nt":
            import msvcrt
            stream.seek(0)
            if stream.read(1) == b"":
                stream.write(b"0")
                stream.flush()
            stream.seek(0)
            msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            yield
        finally:
            if os.name == "nt":
                stream.seek(0)
                msvcrt.locking(stream.fileno(), msvcrt.LK_UNLCK, 1)
            else:
                fcntl.flock(stream, fcntl.LOCK_UN)


def signature(reference, include_baseline):
    files = []
    for folder in (ROOT / "src/a0509_dynamics_experiment/a0509_dynamics_experiment",
                   ROOT / "src/a0509_dynamics_experiment/config",
                   ROOT / "src/mdpg_1s1_description", ROOT / "src/tcc1_tool_changer_description",
                   ROOT / "src/doosan-robot2/dsr_description2/mujoco_models/a0509",
                   ROOT / "src/dh_gripper/dh_gripper_description/dh_ag145_description"):
        files.extend(p for p in folder.rglob("*") if p.is_file() and
                     "__pycache__" not in p.parts and p.suffix in (".py", ".json", ".yaml", ".xml", ".urdf", ".xacro", ".stl", ".STL"))
    values = {"schema_version": 1, "experiment": 4, "experiment_key": "exp4_tcc1_wide16",
              "name": NAME, "include_baseline": include_baseline,
              "conditions": conditions(include_baseline), "sample_hz": 100,
              "physics_dt_s": .002, "rows_per_trial": ROWS, "duration_s": 452.,
              "initialization": "balanced inverse dynamics at sample zero",
              "mujoco": mj.__version__, "numpy": np.__version__,
              "code_assets_sha256": {p.relative_to(ROOT).as_posix(): sha256(p) for p in sorted(set(files))},
              "reference_sha256": {p: sha256(reference / p) for p in ("manifest.json", "dataset.npz")}}
    if mj.__version__ != "3.2.7":
        raise ValueError("The source campaign requires MuJoCo 3.2.7")
    identity = hashlib.sha256(json.dumps(values, sort_keys=True).encode()).hexdigest()
    return identity, values


def build_scenes(output):
    folder = output / "models/conditions"
    folder.mkdir(parents=True, exist_ok=True)
    scenes = {}
    for condition, gripper, payload in grid.CONDITIONS:
        path = folder / f"{condition}.xml"
        if gripper == "none":
            _standalone_tree(source_paths()[0]).write(path, encoding="utf-8", xml_declaration=True)
        elif gripper == "ag145":
            build_ag145_scene(path, grasp_angle_rad=.60 if payload else None)
        else:
            build_mdpg_scene(path, (0, 0, 0), (0, 0, 0), dynamics_model="box_approx")
        if payload:
            attach_payload(path, load_payload_spec(PAYLOAD, gripper, payload))
        scenes[condition] = path
    for name, gripper, _ in NEW_CONDITIONS:
        scenes[name] = write_scene(scenes[BASE_FOR_NEW[name]], folder / f"{name}.xml", gripper,
                                   tool_changer_type="tcc1", mode="dynamics", config_path=CONFIG)
    return scenes


def check_inertials(model):
    bodies = []
    for i in range(1, model.nbody):
        mass = float(model.body_mass[i])
        inertia = np.sort(model.body_inertia[i])
        if mass == 0:
            continue
        if (not np.isfinite(np.r_[mass, inertia, model.body_ipos[i]]).all() or mass <= 0 or
                inertia[0] <= 0 or inertia[2] > inertia[:2].sum() + 1e-10):
            raise ValueError(f"Invalid inertia: {model.body(i).name}")
        bodies.append({"name": model.body(i).name, "mass_kg": mass,
                       "com_body_m": model.body_ipos[i].tolist(),
                       "principal_inertia_kg_m2": model.body_inertia[i].tolist(),
                       "principal_axes_wxyz": model.body_iquat[i].tolist()})
    return bodies


def decomposition(model, data, gravity, q, dq, ddq):
    data.qpos[:], data.qvel[:] = q, dq
    mj.mj_forward(model, data)
    if data.ncon:
        raise ValueError("Contact in reference trajectory")
    passive = data.qfrc_passive.copy()
    bias = data.qfrc_bias.copy()
    mass_acc = np.empty(model.nv)
    mj.mj_mulM(model, data, mass_acc, np.asarray(ddq, dtype=float))
    gravity.qpos[:], gravity.qvel[:] = q, 0
    mj.mj_forward(model, gravity)
    g = gravity.qfrc_bias.copy()
    data.qacc[:] = ddq
    mj.mj_inverse(model, data)
    constraint = data.qfrc_constraint.copy()
    tau = data.qfrc_inverse.copy()
    parts = {"inertia": mass_acc, "gravity": g, "coriolis": bias - g,
             "passive": passive, "constraint": constraint, "inverse": tau}
    error = np.max(np.abs(tau - (mass_acc + bias - passive - constraint)))
    if not np.isfinite(tau).all() or error > TORQUE_ATOL:
        raise ValueError(f"Inverse dynamics decomposition mismatch: {error} Nm")
    return parts, float(error)


def validate_reference(reference, scenes, plans):
    manifest = read_json(reference / "manifest.json")
    expected = {(c, f"T{i}") for c, _, _ in grid.CONDITIONS for i in range(1, 17)}
    records = manifest["trials"]
    if (manifest.get("profile") != "wide16_v3" or manifest.get("stride") != 25 or
            manifest.get("conditions") != [c for c, _, _ in grid.CONDITIONS] or
            len(records) != 112 or {(r["condition"], r["trajectory"]) for r in records} != expected or
            any(r["source_rows"] != ROWS or r["selected_rows"] != 1809 or
                r["split"] != SPLITS[r["trajectory"]] or r["trial"] != "trial_001" for r in records) or
            sha256(reference / "dataset.npz") != manifest["dataset_sha256"]):
        raise ValueError("Reference must be the intact 112-group Wide16 v3 archive (stride 25)")
    results = {}
    with np.load(reference / "dataset.npz", allow_pickle=False) as archive:
        features, labels = archive["features"], archive["tau_reference"]
        if features.shape != (202608, 22) or labels.shape != (202608, 6):
            raise ValueError("Wrong reference array dimensions")
        for code, (condition, _, _) in enumerate(grid.CONDITIONS):
            model = mj.MjModel.from_xml_path(str(scenes[condition]))
            data = mj.MjData(model)
            error, target_error = 0., 0.
            for number in range(1, 17):
                mask = (archive["condition"] == code) & (archive["trajectory"] == number)
                states, torques = features[mask], labels[mask]
                if len(states) != 1809 or not np.isfinite(states).all() or not np.isfinite(torques).all():
                    raise ValueError(f"Invalid archive group {condition}/T{number}")
                q = np.asarray(plans[f"T{number}"][1])[::25]
                target_error = max(target_error, float(np.max(np.abs(states[:, :6] - q))))
                for row, label in zip(states, torques):
                    data.qpos[:], data.qvel[:] = row[:6], row[6:12]
                    mj.mj_forward(model, data)
                    data.qacc[:] = row[12:18]
                    mj.mj_inverse(model, data)
                    error = max(error, float(np.max(np.abs(data.qfrc_inverse - label))))
            if error > BASELINE_ATOL or target_error > .05:
                raise ValueError(f"Archived baseline differs: {condition}: tau={error} Nm, q={target_error} rad")
            results[condition] = {"rows_checked": 28944, "torque_max_error_nm": error,
                                  "actual_vs_reference_max_error_rad": target_error}
            print(f"REFERENCE {condition}: torque error {error:.3g} Nm", flush=True)
    return {"pass": True, "groups": 112, "rows": 202608, "checks": results,
            "raw_100hz_files_available": False,
            "scope": "Archived 4 Hz float32 actual states/labels matched to the unchanged 100 Hz generator; original raw 100 Hz files are not present"}


class SampleAudit:
    def __init__(self, plans):
        self.plans = plans
        self.max_closure_nm = 0.
        self.max_mass_bias_nm = 0.
        self.initial_error = 0.
        self.samples = 0

    def __call__(self, sample, model, data, inverse, mass, lanes):
        closure = np.max(np.abs(inverse.qfrc_inverse - data.qfrc_actuator - data.qfrc_applied))
        equation = np.max(np.abs(inverse.qfrc_inverse -
                                  (mass @ data.qacc + data.qfrc_bias - data.qfrc_passive - inverse.qfrc_constraint)))
        self.max_closure_nm = max(self.max_closure_nm, float(closure))
        self.max_mass_bias_nm = max(self.max_mass_bias_nm, float(equation))
        if not np.isfinite(np.r_[data.qpos, data.qvel, data.qacc, inverse.qfrc_inverse]).all():
            raise ValueError("Nonfinite actual state or torque")
        if max(closure, equation) > TORQUE_ATOL:
            raise ValueError(f"Actual-state torque balance failed at sample {sample}: {closure}, {equation}")
        low, high = np.asarray(POSITION_LIMITS).T
        for lane in lanes:
            q, dq, ddq = data.qpos[lane["qpos"]], data.qvel[lane["dof"]], data.qacc[lane["dof"]]
            if np.any(q < low) or np.any(q > high) or np.any(np.abs(dq) > VELOCITY_LIMITS) or np.any(np.abs(ddq) > ACCELERATION_LIMITS):
                raise ValueError(f"Actual state limit at {lane['trajectory_id']} sample {sample}")
            if sample == 0:
                plan = self.plans[lane["trajectory_id"]]
                error = max(np.max(np.abs(q - plan[1][0])), np.max(np.abs(dq - plan[3][0])),
                            np.max(np.abs(ddq - plan[4][0])))
                self.initial_error = max(self.initial_error, float(error))
                if error > 1e-7:
                    raise ValueError(f"Unbalanced initialization: {error}")
        self.samples += 1

    def report(self):
        return {"pass": self.samples > 0, "samples": self.samples,
                "inverse_vs_total_effort_max_error_nm": self.max_closure_nm,
                "mass_bias_passive_constraint_max_error_nm": self.max_mass_bias_nm,
                "initial_q_dq_ddq_max_error": self.initial_error,
                "total_effort_definition": "qfrc_actuator + qfrc_applied; qfrc_actuator alone is the legacy position servo"}


def make_plans():
    return {f"T{i}": grid._plan(None, f"T{i}", "wide16") for i in range(1, 17)}


def preflight(output, reference, include_baseline, identity):
    scenes = build_scenes(output)
    plans = make_plans()
    report = {"identity": identity, "pass": False, "reference": validate_reference(reference, scenes, plans),
              "conditions": {}, "decomposition_equation": "tau_inverse = M*ddq + gravity + coriolis - passive - constraint",
              "initialization_change": "Sample 0 is balanced before logging; existing data remain unchanged"}
    validation_root = output / "validation" / ("preflight_" + uuid.uuid4().hex)
    component_path = validation_root / "dynamics_components.csv"
    component_path.parent.mkdir(parents=True, exist_ok=True)
    with component_path.open("w", newline="", encoding="utf-8") as stream:
        fields = ["condition", "trajectory", "sample", "time_s", "joint", "inertia", "gravity", "coriolis", "passive", "constraint", "inverse"]
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for index, (condition, gripper, payload) in enumerate(conditions(include_baseline)):
            model = mj.MjModel.from_xml_path(str(scenes[condition]))
            if model.nq != 6 or model.nv != 6 or [model.joint(i).name for i in range(6)] != list(grid.JOINT_NAMES):
                raise ValueError("Unexpected joint order")
            baseline = mj.MjModel.from_xml_path(str(scenes[BASE_FOR_NEW.get(condition, condition)]))
            for name in ("dof_damping", "dof_frictionloss", "dof_armature", "jnt_range", "actuator_gainprm", "actuator_biasprm", "actuator_ctrlrange"):
                if not np.array_equal(getattr(model, name), getattr(baseline, name)):
                    raise ValueError(f"Changed baseline physics: {name}")
            for name in ("timestep", "integrator", "solver", "iterations", "tolerance", "gravity", "cone", "jacobian", "disableflags", "enableflags"):
                if not np.array_equal(getattr(model.opt, name), getattr(baseline.opt, name)):
                    raise ValueError(f"Changed physics option: {name}")
            config = load_configuration(CONFIG, gripper, "dynamics")
            added_mass = float(model.body_mass.sum() - baseline.body_mass.sum())
            expected_mass = (config["components"]["master"]["mass_kg"] +
                             (config["components"]["tool"]["mass_kg"] if gripper != "none" else 0)) if condition in TCC1_CONDITIONS else 0.
            if abs(added_mass - expected_mass) > 1e-9 or abs(model.opt.timestep - .002) > 1e-12:
                raise ValueError(f"Wrong assembled mass or timestep for {condition}")
            inertials = check_inertials(model)
            data, gravity = mj.MjData(model), mj.MjData(model)
            peak, max_error = np.zeros(6), 0.
            for trajectory, (_plan, q, _tcp, dq, ddq) in plans.items():
                for sample, (position, velocity, accel) in enumerate(zip(q, dq, ddq)):
                    parts, error = decomposition(model, data, gravity, position, velocity, accel)
                    max_error = max(max_error, error)
                    peak = np.maximum(peak, np.abs(parts["inverse"]))
                    if sample % 1000 == 0 or sample == ROWS - 1:
                        for j in range(6):
                            writer.writerow({"condition": condition, "trajectory": trajectory, "sample": sample,
                                             "time_s": sample / 100, "joint": j + 1,
                                             **{k: float(v[j]) for k, v in parts.items()}})
                print(f"PREFLIGHT {index+1}/{len(conditions(include_baseline))} {condition}/{trajectory}", flush=True)
                write_json(output / "preflight_progress.json", {"condition": condition, "trajectory": trajectory,
                           "completed_trajectories": index * 16 + int(trajectory[1:]),
                           "total_trajectories": len(conditions(include_baseline)) * 16})
            if np.any(peak >= np.asarray(grid.TORQUE_LIMITS_NM) * .95):
                raise ValueError(f"Insufficient reference torque margin: {condition}, {peak}")
            # Verify initialization and the unchanged controller over the first second,
            # including shifted T13/T14 and Fourier T16 starts in one shared model.
            lanes = [dict(condition=condition, gripper=gripper, payload_kg=payload, repeat=1, trajectory=t)
                     for t in ("T1", "T13", "T14", "T16")]
            small = {t: (type(p)(p.config, p.points[:101], tuple(i for i in p.waypoint_indices if i < 101)),
                         q[:101], tcp[:101], dq[:101], ddq[:101])
                     for t, (p, q, tcp, dq, ddq) in plans.items() if t in ("T1", "T13", "T14", "T16")}
            audit = SampleAudit(small)
            pilot_root = validation_root / f"initialization_{condition}"
            pilot = grid.collect_batch(pilot_root, scenes, lanes, None, index, 2, campaign="wide16",
                                       initialize_equilibrium=True, sample_validator=audit,
                                       plan_provider=lambda lane: small[lane["trajectory_id"]])
            report["conditions"][condition] = {"mass_kg": float(model.body_mass.sum()), "added_mass_kg": added_mass,
                "inertials": inertials, "peak_reference_torque_nm": peak.tolist(), "decomposition_max_error_nm": max_error,
                "initialization_audit": audit.report(), "controller_smoke": pilot,
                "physics": {"timestep_s": float(model.opt.timestep), "integrator": int(model.opt.integrator),
                            "gravity_m_s2": model.opt.gravity.tolist(), "damping": model.dof_damping.tolist(),
                            "frictionloss": model.dof_frictionloss.tolist()}}
            write_json(validation_root / "preflight.partial.json", report)
    report["pass"] = True
    report["model_sha256"] = {c: sha256(p) for c, p in scenes.items()}
    report["components_sha256"] = sha256(component_path)
    report["components_path"] = component_path.relative_to(output).as_posix()
    report["scope"] = "All 100 Hz planned samples; initial 1 s controller smoke for all selected conditions; every full rollout independently gated"
    write_json(output / "preflight_report.json", report)
    return report


def trial_folder(output, trajectory, condition):
    return output / "simulation" / trajectory / condition / "trial_001"


def completed(output, trajectory, condition, identity, verify_hashes=True, verified=None):
    folder = trial_folder(output, trajectory, condition)
    marker = folder / "completion.json"
    if not marker.exists():
        if folder.exists():
            raise ValueError(f"Uncommitted published trial retained: {folder}. Use another ResultsName")
        return None
    meta, proof = read_json(folder / "metadata.json"), read_json(marker)
    if (proof["identity"] != identity or meta.get("experiment_identity") != identity or
            meta.get("condition_id") != condition or meta.get("trajectory_id") != trajectory or
            meta.get("quality", {}).get("rows_written") != ROWS or not meta.get("torque_audit", {}).get("pass")):
        raise ValueError(f"Trial identity/quality mismatch: {folder}")
    for relative, digest in proof["artifacts_sha256"].items():
        path = (output / relative).resolve()
        cached = verified is not None and verified.get(path) == digest
        if not path.is_relative_to(output.resolve()) or not path.is_file() or (verify_hashes and not cached and sha256(path) != digest):
            raise ValueError(f"Missing or altered completed artifact: {path}")
        if verify_hashes and verified is not None:
            verified[path] = digest
    return {"condition": condition, "trajectory": trajectory, "rows": ROWS,
            "metadata": (folder / "metadata.json").relative_to(output).as_posix(),
            "max_tracking_error_rad": meta["report"]["trajectory_max_tracking_error_rad"][trajectory],
            "completion_sha256": sha256(marker)}


def validate_saved_trial(folder, plan):
    """Verify the saved 100 Hz table and exact targets before publishing it."""
    with (folder / "dynamics.csv").open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames != DYNAMICS_COLUMNS:
            raise ValueError("Changed dynamics CSV schema")
        count = 0
        for count, row in enumerate(reader, 1):
            sample = count - 1
            if sample >= ROWS or abs(float(row["ros_time_s"]) - sample / 100.) > 1e-9:
                raise ValueError("Wrong saved time axis")
            if any(float(row[f"target_q{j+1}"]) != plan[1][sample][j] for j in range(6)):
                raise ValueError("Saved target differs from frozen Wide16 reference")
        if count != ROWS:
            raise ValueError(f"Wrong CSV sample count: {count}")
    with (folder / "trajectory.csv").open(newline="", encoding="utf-8") as stream:
        reader = csv.reader(stream)
        if next(reader) != TRAJECTORY_COLUMNS or sum(1 for _ in reader) != ROWS:
            raise ValueError("Wrong trajectory CSV schema or sample count")


def collect_scene(output, condition_spec, identity, reference):
    condition, gripper, payload = condition_spec
    pre = read_json(output / "preflight_report.json")
    if not pre.get("pass") or pre["identity"] != identity:
        raise ValueError("A matching preflight must pass before collection")
    scenes = {c: output / "models/conditions" / f"{c}.xml" for c in pre["model_sha256"]}
    if any(sha256(p) != pre["model_sha256"][c] for c, p in scenes.items()):
        raise ValueError("Preflight models were changed")
    verified = {}
    pending = [f"T{i}" for i in range(1, 17) if completed(output, f"T{i}", condition, identity, verified=verified) is None]
    if not pending:
        return
    if shutil.disk_usage(output).free < 10 * 1024**3:
        raise ValueError("At least 10 GiB free space is required before a scene")
    attempt = output / "attempts" / condition / uuid.uuid4().hex
    plans = {t: grid._plan(None, t, "wide16") for t in pending}
    lanes = [dict(condition=condition, gripper=gripper, payload_kg=payload, repeat=1, trajectory=t) for t in pending]
    audit = SampleAudit(plans)

    def progress(done, count):
        write_json(output / "workers" / f"{condition}.json", {"condition": condition, "samples": done, "total_samples": count,
                   "trajectories": pending, "fraction": done / count, "updated_unix_s": time.time()})
        print(f"SAMPLES {condition} {done}/{count}", flush=True)

    report = grid.collect_batch(attempt, scenes, lanes, None, 0, 4, campaign="wide16",
                               initialize_equilibrium=True, sample_validator=audit, progress_callback=progress,
                               plan_provider=lambda lane: plans[lane["trajectory_id"]],
                               metadata_extra={"experiment_id": 4, "experiment_key": "exp4_tcc1_wide16",
                                   "experiment_name": NAME, "experiment_identity": identity,
                                   "tool_changer_type": "tcc1" if condition in TCC1_CONDITIONS else "none",
                                   "tool_changer_dynamics_model": "dynamics", "tool_rack_enabled": False,
                                   "baseline_condition_id": BASE_FOR_NEW.get(condition, condition),
                                   "sample_hz": 100, "physics_timestep_s": .002,
                                   "reference_archive": str(reference), "raw_source_available": False,
                                   "sim_initialization": "q=q_ref[0], dq=dq_ref[0]; inverse dynamics balances sample-zero effort before recording"})
    # Publish each completed lane once, with its completion proof already in place.
    # Partial or failed attempts remain untouched and are never used for resume.
    for trajectory in pending:
        source = trial_folder(attempt, trajectory, condition)
        validate_saved_trial(source, plans[trajectory])
        meta = read_json(source / "metadata.json")
        meta["torque_audit"] = audit.report()
        bag = attempt / meta["rosbag_relative_path"]
        meta["rosbag_relative_path"] = bag.relative_to(output).as_posix()
        write_json(source / "metadata.json", meta)
        target = trial_folder(output, trajectory, condition)
        if target.exists():
            raise ValueError(f"Refusing to replace a published trial: {target}")
        hashes = {(target / p.name).relative_to(output).as_posix(): sha256(p)
                  for p in source.iterdir() if p.is_file()}
        hashes.update({p.relative_to(output).as_posix(): sha256(p) for p in bag.iterdir() if p.is_file()})
        write_json(source / "completion.json", {"identity": identity, "rows": ROWS,
                   "artifacts_sha256": hashes, "created_utc": datetime.now(timezone.utc).isoformat()})
        target.parent.mkdir(parents=True, exist_ok=True)
        source.rename(target)
    write_json(attempt / "scene_report.json", {"identity": identity, "report": report, "torque_audit": audit.report()})


def manifest(output, selected, identity, verify_hashes=True):
    verified = {}
    done = [r for c, _, _ in selected for i in range(1, 17)
            if (r := completed(output, f"T{i}", c, identity, verify_hashes, verified)) is not None]
    result = {"identity": identity, "experiment_id": 4, "experiment_key": "exp4_tcc1_wide16", "name": NAME,
              "planned_trials": len(selected) * 16, "completed_trials": len(done), "rows": len(done) * ROWS,
              "complete": len(done) == len(selected) * 16, "trials": done,
              "source_modified": False, "real_robot": False,
              "split_policy": SPLITS, "unseen_condition_policy": "TCC1 conditions are a separate adaptation target; no automatic training-set merge"}
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--reference", type=Path, required=True)
    parser.add_argument("--mode", choices=("plan", "preflight", "collect", "status"), default="plan")
    parser.add_argument("--include-baseline", action="store_true")
    parser.add_argument("--workers", type=int, choices=(1, 2), default=2)
    parser.add_argument("--worker", type=int)
    args = parser.parse_args(argv)
    output, reference = safe_output(args.output, args.reference)
    identity, config = signature(reference, args.include_baseline)
    selected = conditions(args.include_baseline)
    print(f"Experiment 4 | Wide16 v3 | {len(selected)*16} trials | {len(selected)*16*ROWS:,} rows | {output}", flush=True)
    if args.mode == "plan":
        print("100 Hz recording, 500 Hz physics, unchanged position servo + inverse dynamics / PD; 4 CPUs, up to two independent conditions", flush=True)
        print("Estimate: approximately 15-25 GiB per 112 trials (CSV + shared ROS bags); measured pilot/runtime progress provides ETA", flush=True)
        return 0
    if args.mode == "status":
        print(json.dumps(manifest(output, selected, identity), indent=2), flush=True)
        return 0
    output.mkdir(parents=True, exist_ok=True)
    if args.worker is not None:
        if not 0 <= args.worker < len(selected) or args.mode != "collect":
            parser.error("Invalid collection worker index")
        collect_scene(output, selected[args.worker], identity, reference)
        return 0
    with run_lock(output):
        config_path = output / "experiment.json"
        if config_path.exists() and read_json(config_path)["identity"] != identity:
            raise ValueError("Different source/code/runtime/scope. Use a new ResultsName")
        if not config_path.exists():
            write_json(config_path, {"identity": identity, **config})
        if args.mode == "preflight":
            report_path = output / "preflight_report.json"
            if report_path.exists() and read_json(report_path).get("pass") and read_json(report_path)["identity"] == identity:
                print("Matching preflight already passed", flush=True)
            else:
                preflight(output, reference, args.include_baseline, identity)
            return 0
        pre = read_json(output / "preflight_report.json")
        if not pre.get("pass") or pre["identity"] != identity:
            raise ValueError("Run matching -Preflight before -Collect")
        collect_workers(output, reference, selected, identity, args.workers, args.include_baseline)
        final = manifest(output, selected, identity)
        # Check source bytes again at completion. The container also mounts them read-only.
        if signature(reference, args.include_baseline)[0] != identity:
            raise ValueError("Source/code changed during collection")
        write_json(output / "manifest.json", final)
        print(f"COMPLETE {final['completed_trials']}/{final['planned_trials']} trials, {final['rows']:,} rows", flush=True)
        return 0 if final["complete"] else 2


def collect_workers(output, reference, selected, identity, workers, include_baseline):
    """Bounded process scheduling; each condition keeps its own physics and files."""
    pending = []
    for index, (condition, _, _) in enumerate(selected):
        verified = {}
        if all(completed(output, f"T{i}", condition, identity, verified=verified) is not None for i in range(1, 17)):
            print(f"SKIP {condition}: all 16 trials validated", flush=True)
        else:
            pending.append(index)
    active = {}
    started, announced = time.monotonic(), 0.
    logs = output / "logs"
    logs.mkdir(exist_ok=True)
    try:
        while pending or active:
            while pending and len(active) < workers:
                if shutil.disk_usage(output).free < 10 * 1024**3:
                    raise ValueError("Need at least 10 GiB free storage")
                index = pending.pop(0)
                condition = selected[index][0]
                write_json(output / "workers" / f"{condition}.json", {"condition": condition, "samples": 0,
                           "total_samples": ROWS, "trajectories": [], "fraction": 0., "updated_unix_s": time.time()})
                command = [sys.executable, "-u", "-m", __package__ + ".experiment4_tcc1", "--output", str(output),
                           "--reference", str(reference), "--mode", "collect", "--worker", str(index)]
                if include_baseline:
                    command.append("--include-baseline")
                log = (logs / f"{condition}_{uuid.uuid4().hex[:8]}.log").open("w", encoding="utf-8")
                process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
                active[index] = (process, log)
                print(f"SCENE {index+1}/{len(selected)}: {condition}", flush=True)
            for index, (process, log) in list(active.items()):
                code = process.poll()
                if code is None:
                    continue
                log.close()
                del active[index]
                if code:
                    raise RuntimeError(f"Scene {selected[index][0]} failed ({code}); inspect {logs}. Completed trials retained")
                print(f"VALIDATED {selected[index][0]}", flush=True)
            status = manifest(output, selected, identity, verify_hashes=False)
            running = []
            progress_trials = float(status["completed_trials"])
            for index in active:
                condition = selected[index][0]
                p = read_json(output / "workers" / f"{condition}.json")
                # Publication can overlap a progress poll. Do not count published
                # trajectories twice while their worker is validating the files.
                remaining = sum(completed(output, t, condition, identity, False) is None for t in p["trajectories"])
                progress_trials += remaining * p["fraction"]
                running.append(p)
            status.update(progress_trials=progress_trials, active_workers=running,
                          wall_seconds_this_invocation=time.monotonic() - started)
            write_json(output / "manifest.json", {k: v for k, v in status.items() if k not in ("active_workers", "progress_trials")})
            write_json(output / "progress.json", status)
            if time.monotonic() - announced >= 10:
                print(f"PROGRESS {progress_trials:.1f}/{status['planned_trials']} | " +
                      ", ".join(f"{p['condition']} {p['fraction']:.1%}" for p in running), flush=True)
                announced = time.monotonic()
            if active:
                time.sleep(2)
    finally:
        for process, log in active.values():
            if process.poll() is None:
                process.terminate()
        for process, log in active.values():
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            log.close()


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("Interrupted. Repeat the same command to resume; completed trials are immutable.", flush=True)
        raise SystemExit(130)
