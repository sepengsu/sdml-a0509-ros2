"""Physics and recovery regressions for the immutable Experiment 4 campaign."""
from dataclasses import replace
import json
from pathlib import Path

import mujoco as mj
import numpy as np
import pytest

from a0509_dynamics_experiment import experiment4_tcc1 as exp
from a0509_dynamics_experiment import grid_simulation as grid


@pytest.fixture(scope="module")
def scenes(tmp_path_factory):
    return exp.build_scenes(tmp_path_factory.mktemp("experiment4"))


def test_scope_and_one_to_one_baseline_mapping():
    assert len(exp.conditions(False)) * 16 == 112
    assert len(exp.conditions(True)) * 16 == 224
    assert set(exp.BASE_FOR_NEW.values()) == {c for c, _, _ in grid.CONDITIONS}
    assert exp.BASE_FOR_NEW["tcc1_master_p0"] == "bare_p0"


def test_decomposition_includes_existing_viscous_damping(scenes):
    model = mj.MjModel.from_xml_path(str(scenes["tcc1_ag145_p10"]))
    data, gravity = mj.MjData(model), mj.MjData(model)
    q = np.array([-.5, -.1, .3, 0, -.2, 0])
    dq = np.array([.01, -.02, .01, -.03, .02, -.01])
    parts, error = exp.decomposition(model, data, gravity, q, dq, np.ones(6) * .005)
    assert error < 1e-8
    assert np.linalg.norm(parts["passive"]) > 1
    np.testing.assert_allclose(parts["inverse"], parts["inertia"] + parts["gravity"] +
                               parts["coriolis"] - parts["passive"] - parts["constraint"], atol=1e-8)
    base = mj.MjModel.from_xml_path(str(scenes["ag145_p10"]))
    assert model.body_mass.sum() - base.body_mass.sum() == pytest.approx(.593)


def short_plan(trajectory):
    p, q, tcp, dq, ddq = grid._plan(None, trajectory, "wide16")
    return replace(p, points=p.points[:11], waypoint_indices=(0,)), q[:11], tcp[:11], dq[:11], ddq[:11]


def test_sample_zero_balances_gravity_and_legacy_controller_is_reused(scenes, tmp_path):
    trajectory = "T13"
    plans = {trajectory: short_plan(trajectory)}
    audit = exp.SampleAudit(plans)
    lanes = [dict(condition="tcc1_mdpg_p10", gripper="mdpg_1s1", payload_kg=1., repeat=1, trajectory=trajectory)]
    report = grid.collect_batch(tmp_path, scenes, lanes, None, 0, 1, campaign="wide16",
                                initialize_equilibrium=True, sample_validator=audit,
                                plan_provider=lambda lane: plans[trajectory])
    assert report["torque_limit_samples"] == 0
    assert audit.samples == 11
    assert audit.initial_error < 1e-7
    assert audit.max_closure_nm < 1e-7
    assert (tmp_path / "simulation/T13/tcc1_mdpg_p10/trial_001/dynamics.csv").is_file()


def test_audit_rejects_original_unbalanced_first_row(scenes, tmp_path):
    plans = {"T1": short_plan("T1")}
    lanes = [dict(condition="tcc1_master_p0", gripper="none", payload_kg=0., repeat=1, trajectory="T1")]
    with pytest.raises(ValueError, match="Unbalanced initialization|Actual state limit"):
        grid.collect_batch(tmp_path, scenes, lanes, None, 0, 1, campaign="wide16",
                           sample_validator=exp.SampleAudit(plans), plan_provider=lambda lane: plans["T1"])


def test_resume_refuses_corrupt_completed_data(tmp_path):
    folder = exp.trial_folder(tmp_path, "T1", "tcc1_master_p0")
    folder.mkdir(parents=True)
    data = folder / "dynamics.csv"
    data.write_text("original data\n")
    exp.write_json(folder / "metadata.json", {"experiment_identity": "test", "condition_id": "tcc1_master_p0",
                   "trajectory_id": "T1", "quality": {"rows_written": exp.ROWS}, "torque_audit": {"pass": True},
                   "report": {"trajectory_max_tracking_error_rad": {"T1": .001}}})
    exp.write_json(folder / "completion.json", {"identity": "test", "artifacts_sha256": {
        data.relative_to(tmp_path).as_posix(): exp.sha256(data)}})
    assert exp.completed(tmp_path, "T1", "tcc1_master_p0", "test") is not None
    data.write_text("changed data\n")
    with pytest.raises(ValueError, match="altered"):
        exp.completed(tmp_path, "T1", "tcc1_master_p0", "test")
    with pytest.raises(ValueError, match="identity"):
        exp.completed(tmp_path, "T1", "tcc1_master_p0", "other")


def test_output_cannot_overlap_reference(tmp_path):
    with pytest.raises(ValueError, match="disjoint"):
        exp.safe_output(tmp_path, tmp_path / "archive")
    with pytest.raises(ValueError, match="disjoint"):
        exp.safe_output(tmp_path / "archive/run", tmp_path / "archive")


def test_parallel_failure_stops_the_other_worker(tmp_path, monkeypatch):
    processes = []

    class Process:
        def __init__(self, *args, **kwargs):
            self.index = len(processes)
            self.stopped = False
            processes.append(self)

        def poll(self):
            return 7 if self.index == 0 else None

        def terminate(self):
            self.stopped = True

        def wait(self, timeout):
            return -15

    monkeypatch.setattr(exp.subprocess, "Popen", Process)
    monkeypatch.setattr(exp, "completed", lambda *args, **kwargs: None)
    with pytest.raises(RuntimeError, match="failed"):
        exp.collect_workers(tmp_path, tmp_path / "source", exp.conditions(False)[:2], "test", 2, False)
    assert len(processes) == 2
    assert processes[1].stopped
    assert (tmp_path / "workers/tcc1_master_p0.json").is_file()
    assert (tmp_path / "workers/tcc1_ag145_p0.json").is_file()
