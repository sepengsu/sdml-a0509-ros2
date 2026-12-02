"""Checks for chain-rule scaling, physical rejection and crash-safe completion."""
import importlib.util
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

import numpy as np
import psutil

MODULE = Path(__file__).resolve().parents[1] / "generate_speed_data.py"
SPEC = importlib.util.spec_from_file_location("speed_data", MODULE)
speed = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(speed)


class SpeedDataTests(unittest.TestCase):
    def states(self):
        x = np.zeros((4, 22))
        x[:, 0] = (.01, .02, .03, .04)
        x[:, 6:12] = .02
        x[:, 12:18] = .03
        x[:, 18] = 1
        return x, np.array((30., 30.1, 30.2, 30.3))

    def test_time_scaling_preserves_geometry_and_source(self):
        x, t = self.states()
        old = x.copy()
        scaled, times = speed.scale_states(x, t, 1.5)
        np.testing.assert_array_equal(x, old)
        np.testing.assert_array_equal(scaled[:, :6], old[:, :6])
        np.testing.assert_array_equal(scaled[:, 18:], old[:, 18:])
        np.testing.assert_allclose(scaled[:, 6:12], .03)
        np.testing.assert_allclose(scaled[:, 12:18], .0675)
        np.testing.assert_allclose(times, t / 1.5)

    def test_scaling_rejects_bad_times_and_nonfinite_input(self):
        x, t = self.states()
        for bad in (np.array((0., 0., 1., 2.)), np.array((0., 1., np.nan, 3.))):
            with self.assertRaises(ValueError):
                speed.scale_states(x, bad, 1.5)
        x[0, 0] = np.nan
        with self.assertRaises(ValueError):
            speed.scale_states(x, t, 1.5)

    def test_acceleration_limit_remains_enforced(self):
        x, t = self.states()
        x[:, 12] = .5
        with self.assertRaises(speed.QualityRejected):
            speed.scale_states(x, t, 1.5)

    def test_source_and_output_paths_cannot_escape(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ValueError):
                speed.contained(Path(directory), "../outside.npz")

    def test_completion_requires_checksum_and_matching_source(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            path = root / "chunk.npz"
            np.savez_compressed(path, features=np.zeros((2, 22)))
            job = {"relative_npz": "chunk.npz", "speed_scale": 1.5, "source": {"npz_sha256": "source"}}
            meta = {"identity": "run", "status": "complete", "source_npz_sha256": "source",
                    "speed_scale": 1.5, "npz_sha256": speed.sha256(path)}
            speed.write_json(path.with_suffix(".json"), meta)
            self.assertIsNotNone(speed.complete(root, job, "run"))
            self.assertIsNone(speed.complete(root, job, "other"))
            with path.open("ab") as stream:
                stream.write(b"corrupt")
            self.assertIsNone(speed.complete(root, job, "run"))

    def test_incomplete_npz_is_not_a_completed_job(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            np.savez_compressed(root / "chunk.npz", features=np.zeros((2, 22)))
            job = {"relative_npz": "chunk.npz", "speed_scale": 1.5, "source": {"npz_sha256": "source"}}
            self.assertIsNone(speed.complete(root, job, "run"))

    def test_process_lock_prevents_duplicate_writers(self):
        with tempfile.TemporaryDirectory() as directory:
            with speed.run_lock(Path(directory)):
                with self.assertRaises(OSError):
                    with speed.run_lock(Path(directory)):
                        pass

    def test_lugre_cannot_be_silently_substituted(self):
        config = {"friction_base_nm": [1]*6, "viscous_base_nm_s_rad": [1]*6}
        with self.assertRaises(ValueError):
            speed.stateless_friction(np.zeros((4, 6)), config, [{"model": "lugre", "scale": 1}])

    def test_effort_filter_keeps_a_common_state_set_without_clipping(self):
        reference = np.zeros((4, 6))
        reference[0, 3] = 49
        delta = np.zeros((4, 12, 6))
        delta[0, 7, 3] = 2
        keep = speed.effort_mask(reference, delta)
        np.testing.assert_array_equal(keep, [False, True, True, True])
        self.assertEqual(reference[0, 3] + delta[0, 7, 3], 51)

    def test_effort_filter_rejects_chunks_with_most_states_outside_limits(self):
        reference = np.zeros((4, 6))
        reference[:3, 3] = 51
        with self.assertRaises(speed.QualityRejected):
            speed.effort_mask(reference, np.zeros((4, 12, 6)))

    def test_worker_cleanup_includes_interpreter_descendants(self):
        command = "import subprocess,sys,time; subprocess.Popen([sys.executable,'-c','import time; time.sleep(30)']); time.sleep(30)"
        process = subprocess.Popen([sys.executable, "-c", command])
        children = []
        try:
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                children = psutil.Process(process.pid).children(recursive=True)
                if len(children) >= 2:
                    break
                time.sleep(.05)
            self.assertTrue(children)
            self.assertGreater(speed.private_memory(process.pid), 0)
            speed.kill_worker(process)
            _, alive = psutil.wait_procs(children, timeout=3)
            self.assertEqual(alive, [])
        finally:
            if process.poll() is None:
                speed.kill_worker(process)


if __name__ == "__main__":
    unittest.main()
