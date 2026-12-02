"""Verify analytic retiming and genuinely integrated, continuous feedback states."""
import csv
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import mujoco as mj
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import collect_speed_simulation as sim


class SimulationTests(unittest.TestCase):
    def test_retiming_matches_original_geometry_and_chain_rule(self):
        plan = sim.generate_wide("T15")
        indices = [0, 100, 101, 12345, 30000, 45100, 45200]
        points = [plan.points[i] for i in indices]
        times = np.array([1.+(p.time_s-1.)/1.5 for p in points])
        q, dq, ddq = sim.target_states("T15", 1.5, times)
        np.testing.assert_allclose(q, [p.q_rad for p in points], atol=1e-12)
        np.testing.assert_allclose(dq, np.array([p.dq_rad_s for p in points])*1.5, atol=1e-12)
        np.testing.assert_allclose(ddq, np.array([p.ddq_rad_s2 for p in points])*2.25, atol=1e-12)

    def test_reference_derivatives_match_time_axis(self):
        h, t = 1e-3, 70.
        q, dq, ddq = sim.target_states("T16", 1.5, np.array([t-h, t, t+h]))
        np.testing.assert_allclose((q[2]-q[0])/(2*h), dq[1], atol=1e-8)
        np.testing.assert_allclose((q[2]-2*q[1]+q[0])/h**2, ddq[1], atol=1e-8)

    def test_fallback_speeds_never_exceed_requested_speed(self):
        self.assertEqual(sim.speed_candidates(1.5), [1.5, 1.25, 1.1, 1.])
        self.assertEqual(sim.speed_candidates(1.05), [1.05, 1.])

    def test_failed_physical_rollouts_retry_whole_slower_trials(self):
        def plan(model, trajectory, speed):
            return speed, np.array([0., .01]), (), (), []
        with patch.object(sim, "choose_plan", side_effect=plan), patch.object(
                sim, "rollout", side_effect=[sim.QualityRejected("acceleration"),
                                             sim.QualityRejected("torque"), ({"data": "whole trial"}, {})]) as run:
            speed, _, arrays, _, attempts = sim.feasible_rollout(None, "T15", 1.5, Path("unused"))
        self.assertEqual(speed, 1.1)
        self.assertEqual(run.call_count, 3)
        self.assertEqual(arrays, {"data": "whole trial"})
        self.assertEqual([item["speed"] for item in attempts], [1.5, 1.25])

    def test_feedback_uses_mj_step_without_resetting_actual_position(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            model = sim.motor_model("bare_p0", root / "bare.xml")
            self.assertEqual(model.nu, 6)
            np.testing.assert_allclose(model.actuator_ctrlrange[:, 1], sim.TORQUE_LIMITS)
            times = np.arange(11)/100.
            target = sim.target_states("T1", 1.5, times)
            inverse = mj.MjData(model)
            ff = np.array([sim.required_torque(model, inverse, *state) for state in zip(*target)])
            folder = root / "T1/bare_p0/trial_001"
            folder.mkdir(parents=True)
            offset = np.array((.00001, 0., 0., 0., 0., 0.))
            arrays, report = sim.rollout(model, "T1", 1.5, times, target, ff, folder, initial_offset=offset)
            q = arrays["features"][:, :6]
            self.assertAlmostEqual(float(q[0, 0]-target[0][0, 0]), .00001, places=7)
            self.assertGreater(float(abs(q[1, 0]-target[0][1, 0])), .000005)
            self.assertLess(float(abs(q[-1, 0]-target[0][-1, 0])), .00001)
            self.assertGreater(float(np.max(np.abs(arrays["features"][:, 6:12]))), 0.)
            self.assertEqual(report["physics_steps"], 50)
            self.assertLess(report["inverse_actuator_max_error_nm"], 1e-3)
            with (folder / "dynamics.csv.partial").open(encoding="utf-8", newline="") as stream:
                self.assertEqual(len(list(csv.DictReader(stream))), 11)


if __name__ == "__main__":
    unittest.main()
