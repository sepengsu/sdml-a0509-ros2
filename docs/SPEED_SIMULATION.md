# Closed-loop speed simulation in PowerShell

This replaces the retired offline speed augmentation. It runs actual MuJoCo
`mj_step` integration with one A0509 at a time. A motor-torque controller
observes the integrated position and velocity every 2 ms and applies
inverse-dynamics feedforward plus PD feedback. The physical robot's qpos is
initialized once; it is never reset to the reference during a rollout.

```powershell
.\scripts\run_speed_simulation.ps1 -Setup
.\scripts\run_speed_simulation.ps1 -Pilot
.\scripts\run_speed_simulation.ps1 -Collect
.\scripts\run_speed_simulation.ps1 -Status
```

Run from the repository root in Windows PowerShell 5.1 or PowerShell 7. Setup
uses the existing `.venv-data`. No Docker, ROS, renderer, or hardware connection
is required. The previous `run_speed_data.ps1 -Collect` is disabled so that it
cannot recreate the deleted offline augmentation.

Default output is `H:/a0509-data/wide16_speed_sim_v1`, selected by
`A0509_DATA_ROOT` in `.env`. Original handoff data and its ZIP are untouched.
Default collection is 7 tool/payload conditions x T1-T16 x one trial = 112
complete rollouts. `-Trials 2` or `3` repeats deterministic simulations; these
are not independent noisy real measurements. The handoff's split remains
train T1-T11/T15, validation T12, test T13/T14/T16.

The reference geometry is the existing analytic Wide16 design. Requested
speed defaults to 1.5x, with the same amplitudes and start/end rest conditions.
Planned joint states and torque are checked before integration. To keep a 5%
torque margin, the collector tries 1.5x, 1.25x, 1.1x, then 1x as needed. It
never raises the original joint effort limits. Each trial explicitly records
`requested_speed_scale`, `actual_speed_scale`, and rejected faster candidates.
The speed is chosen separately for each path/condition; the dataset is not
represented as uniformly 1.5x.

If a faster reference passes preflight but its integrated rollout fails a
quality check, the entire trial is rerun at the next slower feasible speed.
Only a complete passing rollout is published. These physical retries and
their reasons are recorded in `speed_selection_attempts`.

MuJoCo uses 2 ms implicitfast integration (500 Hz). Reference feedforward is
computed at 100 Hz and interpolated at 500 Hz; feedback uses actual integrated
state at 500 Hz. All collisions and actual joint state limits are checked at
every physics step. Any torque saturation, contact, nonfinite state, or
tracking error above 0.05 rad rejects the entire trial. No individual rows are
dropped to pass a trial. The temporary file remains incomplete and is never
counted as accepted training data.

Every accepted trial stores uniform 100 Hz observations:

- `dynamics.csv`: integrated q/dq/ddq, reference q, actual motor force,
  inverse dynamics, bias, 6x6 mass matrix, TCP and model parameters.
- `samples.npz`: 22 actual-state/condition features, time, actuator torque,
  inverse-dynamics torque, and reference q/dq/ddq arrays.
- `metadata.json`: actual speed, tracking and consistency checks, model
  declarations and SHA-256 completion markers.

The model's own damping/frictionloss affects the rollout. There are no
synthetic 12/15-scenario torque labels in this dataset. `tau_actuator_nm` is
simulated motor effort, not a real torque measurement. `tau_reference_nm` is
same-model inverse dynamics at the integrated actual state; agreement is an
internal simulator consistency check, not an independent ground truth.

The pilot runs nine complete rollouts (T1/T5/T15, bare/AG145 1 kg/mDPG 1 kg).
Only a complete matching pilot authorizes collection. `-MaxJobs` can bound a
short test but a truncated pilot cannot authorize the full run. Code, model,
speed or repeat changes require a new `-ResultsName` and pilot.

Only one worker subprocess is active. It exits after each complete rollout.
The supervisor monitors the process tree with a 2 GiB guard, available Windows
RAM (2 GiB before a trial, 1 GiB during it), a 600 s trial timeout, and a 10 GiB
disk reserve. Three consecutive runtime failures stop the run. These guards
reduce resource risk but cannot guarantee that Windows or native libraries
never fail. No global WSL, virtual memory or Docker settings are changed.

Rerun the same command after interruption. SHA-256 validated complete trials
are skipped; incomplete trials are rerun in full. `progress.json`,
`manifest.json`, per-trial logs and saved condition models are under the output
folder. This dataset does not contain ROS bags; native NPZ/CSV retain the actual
simulation observations. Tool/payload inertias and fixed grasp assumptions
remain approximate and are not verified real-robot motion plans.
