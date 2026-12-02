"""Closed-loop, single-robot MuJoCo rollouts. No ROS, Docker or hardware IO."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import shutil
import sys
import time
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

from generate_speed_data import (ROOT, CONDITIONS, SPLITS, TORQUE_LIMITS, QualityRejected,
                                available_ram, build_scene, run_lock, run_worker, sha256, write_json)
from a0509_dynamics_experiment.dataset_exporter import save_dynamics
from a0509_dynamics_experiment.dynamics_logger import DynamicsRecorder
from a0509_dynamics_experiment.dynamics10_safety import POSITION_LIMITS, VELOCITY_LIMITS, ACCELERATION_LIMITS
from a0509_dynamics_experiment.trajectory_generator import JOINT_NAMES
from a0509_dynamics_experiment.wide16_trajectory import (
    DESIGNS, AMPLITUDE_SCALE, DURATION_S, RAMP_S, generate_wide)

DT = .002
SAMPLE_HZ = 100
KP, KD = 150., 20.


def target_states(trajectory, speed, sample_times):
    """Evaluate the original analytic geometry on the compressed time axis."""
    if not 1 <= speed <= 2 or not math.isfinite(speed):
        raise ValueError("Speed must be between 1 and 2")
    home, components = DESIGNS[trajectory]
    t = np.asarray(sample_times, dtype=np.float64)
    base_t = np.clip((t - 1.) * speed, 0., DURATION_S)
    u = np.minimum(np.minimum(base_t, DURATION_S-base_t)/RAMP_S, 1.)
    envelope = 10*u**3 - 15*u**4 + 6*u**5
    first = (30*u**2 - 60*u**3 + 30*u**4)/RAMP_S
    second = (60*u - 180*u**2 + 120*u**3)/RAMP_S**2
    first = np.where(base_t > DURATION_S/2, -first, first)
    q = np.tile(home, (len(t), 1)).astype(float)
    dq, ddq = np.zeros_like(q), np.zeros_like(q)
    for joint, amplitude, cycles, phase in components:
        a = math.radians(amplitude * AMPLITUDE_SCALE[joint])
        omega = 2*math.pi*cycles/DURATION_S
        angle = omega*base_t + phase
        sine, cosine = np.sin(angle), np.cos(angle)
        q[:, joint] += a*envelope*sine
        dq[:, joint] += a*(first*sine + envelope*omega*cosine)*speed
        ddq[:, joint] += a*(second*sine + 2*first*omega*cosine - envelope*omega**2*sine)*speed**2
    hold = (t <= 1.) | (t >= 1.+DURATION_S/speed)
    q[hold] = home
    dq[hold] = 0.
    ddq[hold] = 0.
    return q, dq, ddq


def motor_model(condition, path):
    # Keep arm/tool/payload inertials, damping and collisions from the model builders.
    build_scene(condition, path)
    tree = ET.parse(path)
    root = tree.getroot()
    old = root.find("actuator")
    if old is not None:
        root.remove(old)
    actuators = ET.SubElement(root, "actuator")
    for j, limit in enumerate(TORQUE_LIMITS, 1):
        ET.SubElement(actuators, "motor", name=f"motor_{j}", joint=f"joint_{j}", gear="1",
                      ctrllimited="true", ctrlrange=f"{-limit} {limit}",
                      forcelimited="true", forcerange=f"{-limit} {limit}")
    option = root.find("option")
    if option is None:
        option = ET.SubElement(root, "option")
    option.set("timestep", str(DT))
    option.set("integrator", "implicitfast")
    tree.write(path, encoding="utf-8", xml_declaration=True)
    return mj.MjModel.from_xml_path(str(path))


def required_torque(model, data, q, dq, ddq):
    data.qpos[:] = q
    data.qvel[:] = dq
    mj.mj_forward(model, data)
    if data.ncon:
        raise QualityRejected("Reference pose has a contact")
    data.qacc[:] = ddq
    mj.mj_inverse(model, data)
    return data.qfrc_inverse.copy()


def speed_candidates(requested):
    return sorted({requested, *(s for s in (1.25, 1.1, 1.) if s < requested)}, reverse=True)


def choose_plan(model, trajectory, requested):
    attempts = []
    for speed in speed_candidates(requested):
        # Round only the final stationary interval to a 100 Hz boundary.
        duration = 2. + math.ceil(DURATION_S/speed*SAMPLE_HZ)/SAMPLE_HZ
        times = np.arange(round(duration*SAMPLE_HZ)+1)/SAMPLE_HZ
        q, dq, ddq = target_states(trajectory, speed, times)
        low, high = np.asarray(POSITION_LIMITS).T
        if (np.any((q < low) | (q > high)) or np.any(np.abs(dq) > VELOCITY_LIMITS)
                or np.any(np.abs(ddq) > ACCELERATION_LIMITS)):
            attempts.append({"speed": speed, "reason": "joint state limit"})
            continue
        ff = np.empty_like(q)
        data = mj.MjData(model)
        for i in range(len(times)):
            ff[i] = required_torque(model, data, q[i], dq[i], ddq[i])
        peak = np.max(np.abs(ff), axis=0)
        if np.any(peak > .95*TORQUE_LIMITS):
            attempts.append({"speed": speed, "reason": "planned torque exceeds 95% envelope", "peak_nm": peak.tolist()})
            continue
        return speed, times, (q, dq, ddq), ff, attempts
    raise QualityRejected(f"No feasible speed at or above 1x: {attempts}")


def rollout(model, trajectory, speed, times, target, feedforward, folder, initial_offset=None):
    """Only initialization writes physical qpos; all subsequent states use mj_step."""
    data, inverse_data = mj.MjData(model), mj.MjData(model)
    q_ref, dq_ref, ddq_ref = target
    data.qpos[:] = q_ref[0]
    if initial_offset is not None:
        data.qpos[:] += np.asarray(initial_offset)
    mj.mj_forward(model, data)
    if data.ncon:
        raise QualityRejected("Initial simulated state has a contact")
    count = len(times)
    physics_times = np.arange((count-1)*5+1)*DT
    q_cmd, dq_cmd, _ = target_states(trajectory, speed, physics_times)
    features = np.empty((count, 22), dtype=np.float32)
    actual_tau, inverse_tau = np.empty((count, 6), np.float32), np.empty((count, 6), np.float32)
    condition = folder.parts[-2]
    one_hot = (1., 0., 0.) if condition.startswith("bare") else (0., 1., 0.) if condition.startswith("ag145") else (0., 0., 1.)
    payload = .5 if condition.endswith("p05") else 1. if condition.endswith("p10") else 0.
    tool = "none" if condition.startswith("bare") else "ag145" if condition.startswith("ag145") else "mdpg_1s1"
    recorder = DynamicsRecorder("simulation", trajectory, folder.name, tool, payload, max_age_s=1.)
    save_dynamics((), folder, filename="dynamics.csv.partial")
    site_name = "ag145_tcp" if condition.startswith("ag145") else "mdpg_tcp"
    site = mj.mj_name2id(model, mj.mjtObj.mjOBJ_SITE, site_name)
    flange = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, "link_6")
    max_error, peak_command, inverse_error = 0., np.zeros(6), 0.
    for step in range(len(physics_times)):
        i = min(step//5, count-1)
        # The torque controller observes integrated state on each 2 ms step.
        mj.mj_forward(model, data)
        if data.ncon:
            raise QualityRejected(f"Contact during integration at step {step}")
        alpha = (step % 5)/5.
        ff = (1.-alpha)*feedforward[i] + alpha*feedforward[min(i+1, count-1)]
        command = ff + KP*(q_cmd[step]-data.qpos) + KD*(dq_cmd[step]-data.qvel)
        peak_command = np.maximum(peak_command, np.abs(command))
        if np.any(np.abs(command) > TORQUE_LIMITS):
            raise QualityRejected(f"Controller torque saturation at step {step}")
        data.ctrl[:] = np.clip(command, -TORQUE_LIMITS, TORQUE_LIMITS)
        mj.mj_forward(model, data)
        if not np.isfinite(data.qacc).all() or not np.isfinite(data.qvel).all() or not np.isfinite(data.qpos).all():
            raise RuntimeError("Nonfinite integrated MuJoCo state")
        low, high = np.asarray(POSITION_LIMITS).T
        if (np.any((data.qpos < low) | (data.qpos > high)) or np.any(np.abs(data.qvel) > VELOCITY_LIMITS)
                or np.any(np.abs(data.qacc) > ACCELERATION_LIMITS)):
            raise QualityRejected(f"Integrated joint state limit at step {step}")
        error = float(np.max(np.abs(data.qpos-q_cmd[step])))
        max_error = max(max_error, error)
        if error > .05:
            raise QualityRejected(f"Tracking error exceeds 0.05 rad at step {step}")
        if step % 5 == 0:
            i = step//5
            inverse_tau[i] = required_torque(model, inverse_data, data.qpos, data.qvel, data.qacc)
            actual_tau[i] = data.qfrc_actuator
            inverse_error = max(inverse_error, float(np.max(np.abs(inverse_tau[i]-actual_tau[i]))))
            features[i] = (*data.qpos, *data.qvel, *data.qacc, *one_hot, payload)
            full_mass = np.empty((6, 6))
            mj.mj_fullM(model, full_mass, data.qM)
            physics = {"qpos": tuple(data.qpos), "qvel": tuple(data.qvel), "qacc": tuple(data.qacc),
                       "qfrc_inverse": inverse_tau[i].tolist(), "qfrc_actuator": actual_tau[i].tolist(),
                       "qfrc_applied": tuple(data.qfrc_applied), "qfrc_bias": tuple(data.qfrc_bias),
                       "mass_matrix": full_mass.tolist(), "body_mass": model.body_mass.tolist(),
                       "body_inertia": model.body_inertia.tolist(),
                       "dof_frictionloss": model.dof_frictionloss.tolist(), "dof_damping": model.dof_damping.tolist(),
                       "tcp_position": tuple(1000*(data.site_xpos[site] if site >= 0 else data.xpos[flange]))}
            recorder.ingest_joint_state(JOINT_NAMES, tuple(data.qpos), tuple(data.qvel),
                                         arrival_s=float(times[i]), source_time_s=float(times[i])+1e-6)
            recorder.snapshot(time.time(), float(times[i]), tuple(q_ref[i]), physics, arrival_s=float(times[i]))
            if len(recorder.rows) >= 256:
                save_dynamics(recorder.rows, folder, filename="dynamics.csv.partial", append=True)
                recorder.rows.clear()
        if step+1 < len(physics_times):
            mj.mj_step(model, data)
    save_dynamics(recorder.rows, folder, filename="dynamics.csv.partial", append=True)
    recorder.rows.clear()
    if inverse_error > 1e-3:
        raise RuntimeError(f"Actuator/inverse-dynamics consistency error {inverse_error} Nm")
    return {"features": features, "time_s": times.astype(np.float64), "tau_actuator_nm": actual_tau,
            "tau_reference_nm": inverse_tau, "target_q_rad": q_ref.astype(np.float32),
            "target_dq_rad_s": dq_ref.astype(np.float32), "target_ddq_rad_s2": ddq_ref.astype(np.float32)}, {
                "max_tracking_error_rad": max_error, "peak_command_nm": peak_command.tolist(),
                "torque_limit_samples": 0, "contact_samples": 0, "physics_steps": len(physics_times)-1,
                "inverse_actuator_max_error_nm": inverse_error, "quality": recorder.quality()}


def job_folder(output, job):
    return output / "simulation" / job["trajectory"] / job["condition"] / f"trial_{job['trial']:03d}"


def feasible_rollout(model, trajectory, requested, folder):
    """A failed physical rollout is retried in full, never repaired by row filtering."""
    attempts, tried = [], set()
    for candidate in speed_candidates(requested):
        if candidate in tried:
            continue
        speed, times, target, ff, planned_attempts = choose_plan(model, trajectory, candidate)
        attempts.extend(planned_attempts)
        if speed in tried:
            continue
        tried.add(speed)
        try:
            arrays, report = rollout(model, trajectory, speed, times, target, ff, folder)
        except QualityRejected as error:
            attempts.append({"speed": speed, "reason": "closed-loop rollout rejected", "detail": str(error)})
            continue
        return speed, times, arrays, report, attempts
    raise QualityRejected(f"No complete physical rollout passed: {attempts}")


def run_trial(output, job, requested, identity):
    folder = job_folder(output, job)
    folder.mkdir(parents=True, exist_ok=True)
    model_path = output / "models" / f"{job['condition']}.xml"
    model = motor_model(job["condition"], model_path)
    started = time.monotonic()
    speed, times, arrays, report, attempts = feasible_rollout(model, job["trajectory"], requested, folder)
    partial = folder / "samples.npz.partial"
    with partial.open("wb") as stream:
        np.savez_compressed(stream, **arrays)
    with np.load(partial, allow_pickle=False) as saved:
        if saved["features"].shape != (len(times), 22) or not np.all(np.diff(saved["time_s"]) > 0):
            raise RuntimeError("Saved sample verification failed")
    partial.replace(folder / "samples.npz")
    (folder / "dynamics.csv.partial").replace(folder / "dynamics.csv")
    metadata = {**job, "identity": identity, "status": "complete", "requested_speed_scale": requested,
                "actual_speed_scale": speed, "speed_selection_attempts": attempts,
                "sample_count": len(times), "sample_hz": SAMPLE_HZ, "physics_timestep_s": DT,
                "simulation_duration_s": float(times[-1]), "wall_seconds": time.monotonic()-started,
                "real_robot_measurements": False, "closed_loop_rollouts": True,
                "data_source": "MuJoCo mj_step with torque actuators and inverse-dynamics feedforward plus PD feedback",
                "controller": {"kp_nm_rad": KP, "kd_nm_s_rad": KD, "physics_hz": 500,
                               "feedforward_hz": 100, "feedforward_interpolation": "linear at 500 Hz"},
                "torque_definitions": {"tau_actuator_nm": "simulated motor generalized force, not a real sensor",
                                       "tau_reference_nm": "same-model inverse dynamics evaluated at integrated actual q,dq,ddq"},
                "model_sha256": sha256(model_path), "model_file": str(model_path),
                "npz_sha256": sha256(folder / "samples.npz"), "csv_sha256": sha256(folder / "dynamics.csv"),
                "report": report, "friction_source": "MuJoCo model damping and frictionloss; no synthetic scenario labels",
                "limitations": "Fixed approximate tool/payload models; no real robot, grasp or suction verification. Repeats are deterministic."}
    write_json(folder / "metadata.json", metadata)
    print(f"PASS {job['trajectory']} {job['condition']}: requested {requested}x, actual {speed}x, rows {len(times)}", flush=True)


def completed(output, job, identity):
    folder = job_folder(output, job)
    try:
        meta = json.loads((folder / "metadata.json").read_text(encoding="utf-8"))
        if (meta["identity"] != identity or meta.get("closed_loop_rollouts") is not True
                or meta["status"] != "complete" or meta["report"]["max_tracking_error_rad"] > .05
                or meta["report"]["torque_limit_samples"] != 0 or meta["report"]["contact_samples"] != 0
                or sha256(folder / "samples.npz") != meta["npz_sha256"]
                or sha256(folder / "dynamics.csv") != meta["csv_sha256"]):
            return None
        return meta
    except (OSError, ValueError, KeyError, TypeError):
        return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--mode", choices=("plan", "pilot", "collect", "status"), default="plan")
    parser.add_argument("--speed-scale", type=float, default=1.5)
    parser.add_argument("--trials", type=int, default=1)
    parser.add_argument("--max-jobs", type=int)
    parser.add_argument("--worker", type=int)
    args = parser.parse_args(argv)
    if (not math.isfinite(args.speed_scale) or not 1 < args.speed_scale <= 2
            or not 1 <= args.trials <= 3 or (args.max_jobs is not None and args.max_jobs < 1)):
        parser.error("Speed must be >1 and <=2; trials 1-3; MaxJobs positive")
    output = args.output.resolve()
    files = [Path(__file__), ROOT / "scripts/generate_speed_data.py",
             ROOT / "src/a0509_dynamics_experiment/a0509_dynamics_experiment/wide16_trajectory.py",
             ROOT / "src/a0509_dynamics_experiment/a0509_dynamics_experiment/ag145_model.py",
             ROOT / "src/a0509_dynamics_experiment/a0509_dynamics_experiment/payload_model.py",
             ROOT / "src/a0509_dynamics_experiment/a0509_dynamics_experiment/dynamics10_safety.py",
             ROOT / "src/a0509_dynamics_experiment/a0509_dynamics_experiment/dynamics_logger.py",
             ROOT / "src/a0509_dynamics_experiment/a0509_dynamics_experiment/dataset_exporter.py",
             ROOT / "src/mdpg_1s1_description/mdpg_1s1_description/model.py",
             ROOT / "src/a0509_dynamics_experiment/config/payload_conditions.json"]
    files.extend(sorted((ROOT / "src/doosan-robot2/dsr_description2/mujoco_models/a0509").rglob("*")))
    signature = {"code_assets": {str(p.relative_to(ROOT)): sha256(p) for p in files if p.is_file()},
                 "requested_speed_scale": args.speed_scale, "trials": args.trials,
                 "numpy": np.__version__, "mujoco": mj.__version__, "closed_loop_rollouts": True}
    identity = hashlib.sha256(json.dumps(signature, sort_keys=True).encode()).hexdigest()
    jobs = [dict(trajectory=f"T{i}", condition=condition, trial=trial, split=SPLITS[f"T{i}"])
            for condition in CONDITIONS for i in range(1, 17) for trial in range(1, args.trials+1)]
    if args.worker is not None:
        try:
            run_trial(output, jobs[args.worker], args.speed_scale, identity)
            return 0
        except QualityRejected as error:
            print(f"TRIAL REJECTED: {error}", flush=True)
            return 3
    selected = [i for i, job in enumerate(jobs) if args.mode != "pilot" or (
        job["trajectory"] in ("T1", "T5", "T15") and job["trial"] == 1
        and job["condition"] in ("bare_p0", "ag145_p10", "mdpg_p10"))]
    if args.max_jobs is not None:
        selected = selected[:args.max_jobs]
    print(f"Closed-loop MuJoCo | requested {args.speed_scale}x | {len(selected)}/{len(jobs)} trials | {output}", flush=True)
    print("500 Hz physics, 100 Hz actual-state/actuator recording; one robot at a time.", flush=True)
    if args.mode == "plan":
        return 0
    if args.mode == "status":
        done = [m for job in jobs if (m := completed(output, job, identity))]
        print(f"Validated complete: {len(done)}/{len(jobs)}", flush=True)
        print(f"Actual speed counts: { {str(s): sum(m['actual_speed_scale']==s for m in done) for s in speed_candidates(args.speed_scale)} }", flush=True)
        return 0
    output.mkdir(parents=True, exist_ok=True)
    with run_lock(output):
        config = output / "simulation_config.json"
        if config.is_file() and json.loads(config.read_text(encoding="utf-8"))["identity"] != identity:
            raise RuntimeError("Different simulation code/model/settings. Use a new ResultsName and pilot.")
        write_json(config, {"identity": identity, **signature})
        pilot_path = output / "pilot_report.json"
        if args.mode == "collect":
            pilot = json.loads(pilot_path.read_text(encoding="utf-8")) if pilot_path.is_file() else {}
            if not pilot.get("pass") or pilot.get("identity") != identity:
                raise RuntimeError("A full matching -Pilot must pass before -Collect")
        logs = output / "logs"
        logs.mkdir(exist_ok=True)
        forwarded = ["--output", str(output), "--speed-scale", str(args.speed_scale), "--trials", str(args.trials)]
        done, failed, rejected, consecutive, peak = [], [], [], 0, 0.
        for index in selected:
            job = jobs[index]
            meta = completed(output, job, identity)
            if meta:
                done.append(meta)
                continue
            if available_ram() < 2*1024**3 or shutil.disk_usage(output).free < 10*1024**3:
                raise RuntimeError("Need at least 2 GiB free Windows RAM and 10 GiB free disk")
            log = logs / f"trial_{index:04d}.log"
            print(f"[{len(done)+len(failed)+len(rejected)+1}/{len(selected)}] {job}", flush=True)
            code, memory = run_worker(forwarded, index, log, worker_script=__file__, timeout_s=600)
            peak = max(peak, memory)
            meta = completed(output, job, identity) if code == 0 else None
            if meta:
                done.append(meta)
                consecutive = 0
                print(f"  PASS actual speed={meta['actual_speed_scale']}x, rows={meta['sample_count']}", flush=True)
            else:
                record = {"job": job, "exit_code": code, "log": str(log)}
                (rejected if code == 3 else failed).append(record)
                consecutive = consecutive+1 if code != 3 else 0
                print(log.read_text(encoding="utf-8", errors="replace")[-2000:], flush=True)
            write_json(output / "progress.json", {"identity": identity, "completed": len(done), "selected": len(selected),
                       "failed": failed, "rejected": rejected, "peak_worker_mib": peak, "updated_unix_s": time.time()})
            if consecutive >= 3:
                print("Stopped after three consecutive runtime errors.", flush=True)
                break
        all_done = [meta for job in jobs if (meta := completed(output, job, identity))]
        write_json(output / "manifest.json", {"identity": identity, "dataset_kind": "closed-loop MuJoCo speed rollouts",
                   "closed_loop_rollouts": True, "real_robot_measurements": False, "trial_count": len(all_done),
                   "planned_trials": len(jobs), "sample_rows": sum(m["sample_count"] for m in all_done),
                   "training_ready": len(all_done) == len(jobs), "trials": all_done,
                   "features": "actual q,dq,ddq (18), tool one-hot (3), payload kg (1)",
                   "labels": "simulated actuator force and same-model inverse dynamics at actual states; no synthetic scenarios"})
        if args.mode == "pilot":
            write_json(pilot_path, {"identity": identity, "pass": len(done) == 9 and not failed and not rejected,
                                   "completed": len(done), "required": 9, "peak_worker_mib": peak})
        print(f"Completed={len(done)}, rejected={len(rejected)}, errors={len(failed)}, peak={peak} MiB", flush=True)
        return 0 if len(done) == len(selected) and not failed and not rejected else 2


if __name__ == "__main__":
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("Stopped. Rerun the same command to resume completed simulation trials.", flush=True)
        raise SystemExit(130)
