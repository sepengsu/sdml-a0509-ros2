"""Bounded, resumable offline MuJoCo labels for time-scaled handoff states.

No ROS, renderer, robot connection, or Docker daemon is used. LuGre is excluded:
the handoff does not contain its original generator or internal initial state.
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import ctypes
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
for package in ("a0509_dynamics_experiment", "mdpg_1s1_description"):
    sys.path.insert(0, str(ROOT / "src" / package))
os.environ["OPENBLAS_NUM_THREADS"] = "1"
os.environ["OMP_NUM_THREADS"] = "1"

import mujoco as mj
import numpy as np
import psutil

from a0509_dynamics_experiment.ag145_model import build_ag145_scene
from a0509_dynamics_experiment.dynamics10_safety import (
    ACCELERATION_LIMITS, POSITION_LIMITS, VELOCITY_LIMITS)
from a0509_dynamics_experiment.payload_model import attach_payload, load_payload_spec
from mdpg_1s1_description.model import build_mdpg_scene

CONDITIONS = ("bare_p0", "ag145_p0", "ag145_p05", "ag145_p10", "mdpg_p0", "mdpg_p05", "mdpg_p10")
TORQUE_LIMITS = np.array((194., 194., 163., 50., 50., 50.))
LAWS = ("coulomb", "viscous", "stribeck", "asymmetric")
SPLITS = {**{f"T{i}": "train" for i in (*range(1, 12), 15)}, "T12": "validation",
          **{f"T{i}": "test" for i in (13, 14, 16)}}
PAYLOAD_SPEC = ROOT / "src/a0509_dynamics_experiment/config/payload_conditions.json"


class QualityRejected(ValueError):
    """A physically unsuitable chunk is kept out of the training dataset."""


def sha256(path):
    value = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            value.update(block)
    return value.hexdigest()


def write_json(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".partial")
    temporary.write_text(json.dumps(value, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def contained(root, relative):
    root = Path(root).resolve()
    path = (root / relative).resolve()
    if not path.is_relative_to(root):
        raise ValueError(f"Path escapes dataset: {relative}")
    return path


def scale_states(features, time_s, scale):
    if not math.isfinite(scale) or not 1 < scale <= 2:
        raise ValueError("Speed scale must be greater than 1 and at most 2")
    features = np.asarray(features, dtype=np.float64).copy()
    time_s = np.asarray(time_s, dtype=np.float64)
    if (features.ndim != 2 or features.shape[1] != 22 or not 2 <= len(features) <= 50000
            or time_s.shape != (len(features),) or not np.isfinite(features).all()
            or not np.isfinite(time_s).all() or np.any(np.diff(time_s) <= 0)):
        raise ValueError("Expected finite [N,22] states and strictly increasing [N] time")
    features[:, 6:12] *= scale
    features[:, 12:18] *= scale**2
    low, high = np.asarray(POSITION_LIMITS).T
    if np.any((features[:, :6] < low) | (features[:, :6] > high)):
        raise QualityRejected("Joint position limit")
    if (np.any(np.abs(features[:, 6:12]) > VELOCITY_LIMITS)
            or np.any(np.abs(features[:, 12:18]) > ACCELERATION_LIMITS)):
        raise QualityRejected("Joint velocity/acceleration limit")
    return features, time_s / scale


def stateless_friction(velocity, config, scenarios):
    fc = np.asarray(config["friction_base_nm"])
    viscous = np.asarray(config["viscous_base_nm_s_rad"])
    values = []
    for scenario in scenarios:
        law, strength = scenario["model"], scenario["scale"]
        if law == "viscous":
            value = viscous * velocity
        elif law == "stribeck":
            spec = config[law]
            magnitude = fc * (1 + (spec["static_to_coulomb_ratio"] - 1)
                              * np.exp(-(velocity / spec["transition_rad_s"])**2))
            value = magnitude * np.tanh(velocity / spec["smoothing_rad_s"]) + viscous * velocity
        elif law == "asymmetric":
            spec = config[law]
            magnitude = fc * np.where(velocity >= 0, spec["positive_ratio"], spec["negative_ratio"])
            value = magnitude * np.tanh(velocity / spec["smoothing_rad_s"]) + .5 * viscous * velocity
        elif law == "coulomb":
            value = np.zeros_like(velocity)  # Replaced by MuJoCo frictionloss recalculation.
        else:
            raise ValueError(f"Unsupported friction law: {law}")
        values.append(strength * value)
    return np.stack(values, axis=1)


def effort_mask(reference, delta):
    """Drop entire states, retaining the same inputs across all scenarios."""
    keep = np.all(np.abs(reference[:, None, :] + delta) <= TORQUE_LIMITS, axis=(1, 2))
    if int(keep.sum()) < max(2, math.ceil(.5 * len(reference))):
        raise QualityRejected("Fewer than 50% of states satisfy the original effort limits")
    return keep


def build_scene(condition, output):
    arm = ROOT / "src/doosan-robot2/dsr_description2/mujoco_models/a0509/scene.xml"
    output.parent.mkdir(parents=True, exist_ok=True)
    if condition == "bare_p0":
        scene = ET.parse(arm).getroot()
        include = scene.find("include")
        model_path = arm.parent / include.get("file")
        model = ET.parse(model_path).getroot()
        scene.remove(include)
        scene.find("compiler").attrib.pop("meshdir", None)
        for mesh in model.find("asset").findall("mesh"):
            mesh.set("file", (model_path.parent.parent / mesh.get("file")).resolve().as_posix())
        scene.find("asset").extend(list(model.find("asset")))
        scene.find("worldbody").extend(list(model.find("worldbody")))
        scene.append(model.find("actuator"))
        ET.ElementTree(scene).write(output, encoding="utf-8", xml_declaration=True)
    elif condition.startswith("ag145"):
        build_ag145_scene(output, arm_scene=arm,
                          grasp_angle_rad=.60 if condition in ("ag145_p05", "ag145_p10") else None,
                          include_visuals=False)
    elif condition.startswith("mdpg"):
        build_mdpg_scene(output, (0, 0, 0), (0, 0, 0), arm_scene=arm,
                         dynamics_model="box_approx", include_visuals=False)
    else:
        raise ValueError(f"Unknown condition {condition}")
    mass = .5 if condition.endswith("p05") else 1. if condition.endswith("p10") else 0.
    if mass:
        attach_payload(output, load_payload_spec(PAYLOAD_SPEC,
                       "ag145" if condition.startswith("ag145") else "mdpg_1s1", mass))
    return mj.MjModel.from_xml_path(str(output))


def inverse(model, data, state, check_contact=True):
    data.qpos[:] = state[:6]
    data.qvel[:] = state[6:12]
    mj.mj_forward(model, data)
    if check_contact and data.ncon:
        raise QualityRejected("MuJoCo contact at a supplied state")
    data.qacc[:] = state[12:18]
    mj.mj_inverse(model, data)
    return data.qfrc_inverse.copy()


def generate_chunk(source, output, document, job, identity):
    entry, scale = job["source"], job["speed_scale"]
    path = contained(source, entry["relative_npz"])
    if sha256(path) != entry["npz_sha256"]:
        raise ValueError(f"Source SHA-256 mismatch: {path}")
    with np.load(path, allow_pickle=False) as archive:
        original = archive["features"].astype(np.float64)
        baseline = archive["tau_reference_nm"].astype(np.float64)
        old_delta = archive["delta_friction_nm"].astype(np.float64)
        features, times = scale_states(original, archive["time_s"], scale)
    if baseline.shape != (len(features), 6) or old_delta.shape != (len(features), 15, 6):
        raise ValueError("Source torque array shapes differ from the handoff")
    config = document["config"]
    indices = [i for i, scenario in enumerate(document["scenario_order"]) if scenario["model"] in LAWS]
    scenarios = [document["scenario_order"][i] for i in indices]
    if len(scenarios) != 12 or entry["split"] != SPLITS[entry["trajectory"]]:
        raise ValueError("Source scenario order or trajectory split differs from the handoff")
    # Audit the restored formulas before producing any additional training label.
    restored = stateless_friction(original[:, 6:12], config, scenarios)
    analytic_indices = [i for i, scenario in enumerate(scenarios) if scenario["model"] != "coulomb"]
    if not np.allclose(restored[:, analytic_indices], old_delta[:, indices][:, analytic_indices], atol=2e-5, rtol=1e-5):
        raise ValueError("Restored friction formulas do not reproduce source labels")
    model = build_scene(entry["condition"], output / "models" / f"{entry['condition']}.xml")
    if model.nq != 6 or model.nv != 6 or np.any(model.dof_frictionloss):
        raise ValueError("Expected a six-joint reference model without baseline frictionloss")
    data = mj.MjData(model)
    probes = np.unique(np.linspace(0, len(original)-1, min(32, len(original)), dtype=int))
    error = max(float(np.max(np.abs(inverse(model, data, original[i])-baseline[i]))) for i in probes)
    if error > 1e-3:
        raise ValueError(f"Rebuilt model differs from source torque: {error:.6g} Nm")
    delta = stateless_friction(features[:, 6:12], config, scenarios)
    reference = np.empty((len(features), 6), dtype=np.float64)
    for i, state in enumerate(features):
        reference[i] = inverse(model, data, state)
    friction_base = np.asarray(config["friction_base_nm"])
    for k, scenario in enumerate(scenarios):
        if scenario["model"] != "coulomb":
            continue
        model.dof_frictionloss[:] = friction_base * scenario["scale"]
        friction_data = mj.MjData(model)
        for i in probes:
            reconstructed = inverse(model, friction_data, original[i]) - baseline[i]
            if not np.allclose(reconstructed, old_delta[i, indices[k]], atol=1e-3, rtol=1e-4):
                raise ValueError("Rebuilt Coulomb labels differ from source")
        for i, state in enumerate(features):
            delta[i, k] = inverse(model, friction_data, state) - reference[i]
    if not np.isfinite(reference).all() or not np.isfinite(delta).all():
        raise ValueError("Nonfinite torque output")
    # This is a collection of offline states, not an executable trajectory.
    # Keep only states inside the original effort envelope for all 12 scenarios.
    source_rows = len(features)
    keep = effort_mask(reference, delta)
    source_indices = np.flatnonzero(keep).astype(np.int32)
    features, times, reference, delta = features[keep], times[keep], reference[keep], delta[keep]
    destination = contained(output, job["relative_npz"])
    destination.parent.mkdir(parents=True, exist_ok=True)
    temporary = destination.with_suffix(".npz.partial")
    with temporary.open("wb") as stream:
        np.savez_compressed(stream, time_s=times.astype(np.float32), features=features.astype(np.float32),
                            tau_reference_nm=reference.astype(np.float32), delta_friction_nm=delta.astype(np.float32),
                            source_row_indices=source_indices)
    with np.load(temporary, allow_pickle=False) as check:
        if check["features"].shape != features.shape or check["delta_friction_nm"].shape != delta.shape:
            raise RuntimeError("Saved NPZ validation failed")
    temporary.replace(destination)
    metadata = {**entry, "relative_npz": job["relative_npz"], "speed_scale": scale,
                "identity": identity, "status": "complete", "rows": len(features),
                "time_start_s": float(times[0]), "time_end_s": float(times[-1]),
                "npz_sha256": sha256(destination), "source_npz_sha256": entry["npz_sha256"],
                "source_relative_npz": entry["relative_npz"], "reference_probe_max_error_nm": error,
                "scenario_order": scenarios, "contact_checks": source_rows,
                "source_rows": source_rows, "effort_filtered_rows": source_rows-len(features),
                "retained_fraction": len(features)/source_rows,
                "source_state_sha256": entry["state_sha256"],
                "state_sha256": hashlib.sha256(features.astype(np.float32).tobytes()).hexdigest(),
                "state_hash_definition": "C-order float32 features bytes",
                "source_config_sha256": entry["config_sha256"], "config_sha256": identity,
                "generated_scene_sha256": sha256(output / "models" / f"{entry['condition']}.xml"),
                "max_total_torque_nm": np.max(np.abs(reference[:, None, :] + delta), axis=(0, 1)).tolist(),
                "real_robot_measurements": False, "closed_loop_rollouts": False,
                "limitations": "Offline labels at time-scaled sampled states; no continuous collision or tracking validation. LuGre excluded."}
    # The JSON is the completion marker and is committed after the NPZ.
    write_json(destination.with_suffix(".json"), metadata)
    return metadata


def complete(output, job, identity):
    path = contained(output, job["relative_npz"])
    try:
        meta = json.loads(path.with_suffix(".json").read_text(encoding="utf-8"))
        if (meta.get("identity") != identity or meta.get("status") != "complete"
                or meta.get("source_npz_sha256") != job["source"]["npz_sha256"]
                or meta.get("speed_scale") != job["speed_scale"] or sha256(path) != meta["npz_sha256"]):
            return None
        return meta
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return None


def available_ram():
    if os.name != "nt":
        return math.inf
    class Memory(ctypes.Structure):
        _fields_ = [("length", ctypes.c_ulong), ("load", ctypes.c_ulong)] + [
            (name, ctypes.c_ulonglong) for name in ("total", "available", "pagefile", "pagefree", "virtual", "virtualfree", "extended")]
    info = Memory()
    info.length = ctypes.sizeof(info)
    if not ctypes.windll.kernel32.GlobalMemoryStatusEx(ctypes.byref(info)):
        raise OSError("Cannot read available Windows memory")
    return info.available


def private_memory(pid):
    # Windows venv python.exe can launch the real interpreter as a child.
    parent = psutil.Process(pid)
    processes = [parent, *parent.children(recursive=True)]
    total = 0
    for process in processes:
        try:
            info = process.memory_info()
            total += max(info.rss, getattr(info, "private", 0), getattr(info, "peak_wset", 0))
        except psutil.NoSuchProcess:
            continue
    return total


def kill_worker(process):
    try:
        descendants = psutil.Process(process.pid).children(recursive=True)
    except psutil.NoSuchProcess:
        descendants = []
    for child in reversed(descendants):
        try:
            child.kill()
        except psutil.NoSuchProcess:
            pass
    if process.poll() is None:
        process.kill()
    process.wait()


@contextmanager
def run_lock(output):
    with (output / "run.lock").open("a+b") as stream:
        if stream.tell() == 0:
            stream.write(b"0")
            stream.flush()
        stream.seek(0)
        if os.name == "nt":
            import msvcrt
            msvcrt.locking(stream.fileno(), msvcrt.LK_NBLCK, 1)
        else:
            import fcntl
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            yield
        finally:
            stream.seek(0)
            if os.name == "nt":
                msvcrt.locking(stream.fileno(), msvcrt.LK_UNLCK, 1)


def run_worker(arguments, index, log_path, worker_script=None, timeout_s=180):
    command = [sys.executable, "-u", str(Path(worker_script or __file__).resolve()), *arguments, "--worker", str(index)]
    started, peak = time.monotonic(), 0
    with log_path.open("w", encoding="utf-8") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        try:
            while process.poll() is None:
                try:
                    peak = max(peak, private_memory(process.pid))
                except (OSError, psutil.NoSuchProcess):
                    if process.poll() is not None:
                        break
                    raise
                if peak > 2 * 1024**3:
                    raise RuntimeError("Worker exceeded 2 GiB memory guard")
                if available_ram() < 1024**3:
                    raise RuntimeError("Windows available RAM fell below 1 GiB")
                if time.monotonic() - started > timeout_s:
                    raise RuntimeError(f"Worker exceeded {timeout_s} second timeout")
                time.sleep(.05)
            code = process.wait()
            try:
                peak = max(peak, private_memory(process.pid))
            except (OSError, psutil.NoSuchProcess):
                pass  # A completed process can already have disappeared.
            return code, round(peak / 1024**2, 1)
        finally:
            if process.poll() is None:
                kill_worker(process)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--mode", choices=("plan", "pilot", "collect", "status"), default="plan")
    parser.add_argument("--speed-scales", nargs="+", type=float, default=[1.5])
    parser.add_argument("--max-jobs", type=int)
    parser.add_argument("--worker", type=int)
    args = parser.parse_args(argv)
    if (any(not math.isfinite(s) or not 1 < s <= 2 for s in args.speed_scales)
            or len(set(args.speed_scales)) != len(args.speed_scales)
            or (args.max_jobs is not None and args.max_jobs < 1)):
        parser.error("Use unique speed scales greater than 1 and at most 2, and positive MaxJobs")
    source, output = args.source.resolve(), args.output.resolve()
    if output.is_relative_to(source) or source.is_relative_to(output):
        parser.error("Source and output directories must be separate")
    manifest_path = source / "manifest.json"
    document = json.loads(manifest_path.read_text(encoding="utf-8"))
    code_files = [Path(__file__), PAYLOAD_SPEC,
                  ROOT / "src/a0509_dynamics_experiment/a0509_dynamics_experiment/ag145_model.py",
                  ROOT / "src/a0509_dynamics_experiment/a0509_dynamics_experiment/payload_model.py",
                  ROOT / "src/a0509_dynamics_experiment/a0509_dynamics_experiment/dynamics10_safety.py",
                  ROOT / "src/mdpg_1s1_description/mdpg_1s1_description/model.py"]
    code_files.extend(sorted((ROOT / "src/doosan-robot2/dsr_description2/mujoco_models/a0509").rglob("*")))
    signature = {"source_manifest_sha256": sha256(manifest_path), "speed_scales": args.speed_scales,
                 "code_assets": {str(p.relative_to(ROOT)): sha256(p) for p in code_files if p.is_file()},
                 "mujoco": mj.__version__, "numpy": np.__version__, "scenario_models": LAWS,
                 "effort_policy": "retain only rows feasible for all scenarios; minimum retained fraction 0.5"}
    identity = hashlib.sha256(json.dumps(signature, sort_keys=True).encode()).hexdigest()
    jobs, seen = [], set()
    for scale in args.speed_scales:
        for entry in document["trials"]:
            if entry["condition"] not in CONDITIONS or entry["split"] != SPLITS.get(entry["trajectory"]):
                raise ValueError("Unexpected source condition or split")
            contained(source, entry["relative_npz"])
            if Path(entry["relative_npz"]).suffix != ".npz":
                raise ValueError("Source entry must point to an NPZ")
            relative = f"chunks/speed_{str(scale).replace('.', 'p')}/{entry['trajectory']}/{entry['condition']}/trial_{entry['trial']:03d}.npz"
            if relative in seen:
                raise ValueError("Duplicate source chunk identity")
            seen.add(relative)
            jobs.append({"source": entry, "speed_scale": scale, "relative_npz": relative})
    if len(document["trials"]) != 336:
        raise ValueError("Expected all 336 source chunks from the handoff")
    selected = [i for i, job in enumerate(jobs) if args.mode != "pilot" or (
        job["source"]["trajectory"] in ("T1", "T5", "T15") and job["source"]["trial"] == 1
        and job["source"]["condition"] in ("bare_p0", "ag145_p10", "mdpg_p10"))]
    if args.max_jobs is not None:
        selected = selected[:args.max_jobs]
    if args.worker is not None:
        try:
            generate_chunk(source, output, document, jobs[args.worker], identity)
            return 0
        except QualityRejected as error:
            destination = contained(output, jobs[args.worker]["relative_npz"])
            write_json(destination.with_suffix(".rejected.json"), {
                "identity": identity, "source_npz_sha256": jobs[args.worker]["source"]["npz_sha256"],
                "reason": str(error), "status": "rejected", "relative_npz": jobs[args.worker]["relative_npz"]})
            print(f"QUALITY REJECTED: {error}", flush=True)
            return 3
    print(f"Offline only | speed={args.speed_scales} | selected={len(selected)}/{len(jobs)} | output={output}", flush=True)
    print("12 scenarios (4 friction laws x 3 levels); LuGre excluded; source preserved.", flush=True)
    if args.mode == "plan":
        return 0
    if args.mode == "status":
        done = sum(complete(output, jobs[i], identity) is not None for i in selected)
        print(f"Validated complete: {done}/{len(selected)}", flush=True)
        return 0
    output.mkdir(parents=True, exist_ok=True)
    with run_lock(output):
        config_path = output / "generation_config.json"
        if config_path.is_file() and json.loads(config_path.read_text(encoding="utf-8"))["identity"] != identity:
            raise RuntimeError("Output belongs to different code/data/settings; use a new ResultsName")
        write_json(config_path, {"identity": identity, **signature})
        pilot_path = output / "pilot_report.json"
        if args.mode == "collect":
            if not pilot_path.is_file():
                raise RuntimeError("Run -Pilot first")
            pilot = json.loads(pilot_path.read_text(encoding="utf-8"))
            if not pilot.get("pass") or pilot.get("identity") != identity:
                raise RuntimeError("A full pilot with matching settings must pass first")
        logs = output / "logs"
        logs.mkdir(exist_ok=True)
        forwarded = ["--source", str(source), "--output", str(output), "--speed-scales", *map(str, args.speed_scales)]
        failures, rejected, done, consecutive, peak = [], [], [], 0, 0
        for index in selected:
            job = jobs[index]
            metadata = complete(output, job, identity)
            if metadata:
                done.append(metadata)
                continue
            rejection_path = contained(output, job["relative_npz"]).with_suffix(".rejected.json")
            if rejection_path.is_file():
                rejection = json.loads(rejection_path.read_text(encoding="utf-8"))
                if (rejection.get("identity") == identity
                        and rejection.get("source_npz_sha256") == job["source"]["npz_sha256"]):
                    rejected.append(rejection)
                    continue
            if shutil.disk_usage(output).free < 10 * 1024**3:
                raise RuntimeError("Less than 10 GiB storage remains; rerun after freeing space")
            if available_ram() < 2 * 1024**3:
                raise RuntimeError("Less than 2 GiB Windows RAM available; rerun after freeing memory")
            log = logs / f"job_{index:04d}.log"
            print(f"[{len(done)+len(failures)+len(rejected)+1}/{len(selected)}] {job['relative_npz']}", flush=True)
            code, memory = run_worker(forwarded, index, log)
            peak = max(peak, memory)
            metadata = complete(output, job, identity) if code == 0 else None
            if metadata:
                done.append(metadata)
                consecutive = 0
            else:
                record = {"job": job["relative_npz"], "exit_code": code, "log": str(log)}
                (rejected if code == 3 else failures).append(record)
                consecutive = consecutive + 1 if code != 3 else 0
                print(log.read_text(encoding="utf-8", errors="replace")[-2000:], flush=True)
            write_json(output / "progress.json", {"identity": identity, "selected": len(selected),
                       "completed": len(done), "failed": failures, "rejected": rejected,
                       "peak_worker_mib": peak, "updated_unix_s": time.time()})
            if consecutive >= 3:
                print("Stopped after 3 consecutive runtime errors; see logs before resuming.", flush=True)
                break
        scenarios = [s for s in document["scenario_order"] if s["model"] in LAWS]
        all_done = [meta for job in jobs if (meta := complete(output, job, identity)) is not None]
        write_json(output / "manifest.json", {"dataset_kind": "time-scaled offline MuJoCo inverse dynamics with synthetic friction",
                   "identity": identity, "source_manifest_sha256": signature["source_manifest_sha256"],
                   "real_robot_measurements": False, "closed_loop_rollouts": False,
                   "training_ready": len(all_done) == len(jobs),
                   "partial_collection": len(all_done) != len(jobs), "scenario_order": scenarios,
                   "excluded_models": {"lugre": "Original generator and initial internal state unavailable"},
                   "feature_order": document["feature_order"], "split_policy": document["config"]["split_policy"],
                   "trial_chunks": len(all_done), "state_rows": sum(x["rows"] for x in all_done), "trials": all_done,
                   "limitations": "Sampled-state checks only; no continuous trajectory or closed-loop tracking validation."})
        if args.mode == "pilot":
            expected = 9 * len(args.speed_scales)
            write_json(pilot_path, {"identity": identity, "pass": len(done) == expected and not failures and not rejected,
                                   "completed": len(done), "required": expected, "peak_worker_mib": peak})
        print(f"Complete={len(done)}, rejected={len(rejected)}, runtime errors={len(failures)}, peak worker={peak} MiB", flush=True)
        return 0 if not failures and not rejected and len(done) == len(selected) else 2


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("Stopped. Completed chunks can be resumed with the same command.", flush=True)
        raise SystemExit(130)
