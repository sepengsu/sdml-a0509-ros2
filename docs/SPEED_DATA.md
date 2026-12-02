# Additional offline speed data on Windows

Retired at the user's request. Its generated H: dataset has been deleted and
the PowerShell collection command is disabled. Use
[closed-loop simulation](SPEED_SIMULATION.md) for new data. The remaining code
also supplies shared model-building and process-monitoring utilities.

Run all commands from the repository root in PowerShell:

```powershell
.\scripts\run_speed_data.ps1 -Setup
.\scripts\run_speed_data.ps1
.\scripts\run_speed_data.ps1 -Pilot
.\scripts\run_speed_data.ps1 -Collect
.\scripts\run_speed_data.ps1 -Status
```

The dedicated `.venv-data` uses Python 3.10+ with NumPy 1.26.4 and MuJoCo
3.2.7, plus psutil 7.0.0 for process-tree memory checks. The launcher calls that interpreter directly, so activating the virtual
environment is optional. No Docker, ROS, graphics window, or robot connection
is used. Global Python packages and WSL settings are not changed.
Windows PowerShell 5.1 and PowerShell 7 are supported. Environment checks run
from a Python file, avoiding their different handling of quotes in native
command arguments.

The default source is
`H:/a0509-data/training_datasets_2026-11-22/data/friction_diverse_v1`, selected
through `A0509_DATA_ROOT` in `.env`. New data is written separately under
`H:/a0509-data/friction_speed_v1`. `-SourceRoot`, `-DataRoot`, and `-ResultsName`
override these paths. The original 336 chunks are read without modification.

The default speed is 1.5x. Positions and condition features stay the same;
velocity is multiplied by 1.5, acceleration by 2.25, and time is divided by
1.5. All original samples are retained; therefore their temporal spacing also
changes. This is offline state augmentation, not a new 100 Hz recording or a
closed-loop simulation rollout.

Reference torque is recomputed with the repository's condition models. The
restored model must reproduce source reference torque at 32 points per chunk
within 0.001 Nm. The analytic friction formulas are checked against the original
labels, and Coulomb friction is recalculated through MuJoCo frictionloss.
The output contains **12 scenarios: Coulomb, Viscous, Stribeck, Asymmetric,
each at three strengths**. LuGre is excluded because its original generator
and internal initial state are absent; consumers must read `scenario_order`
instead of assuming the original 15 scenarios. This is a separate dataset
version, not a drop-in replacement for the handoff's five-model training entry.

Train remains T1-T11 and T15, validation T12, test T13/T14/T16. This is the
handoff's split, which differs from the collection package's Wide16 split.

The pilot validates nine full chunks: T1/T5/T15, bare/AG145 1 kg/mDPG 1 kg,
first seeded variant. Full collection requires the pilot to pass for the same
source, speed settings, code and model assets. Full collection targets 336
additional chunks per speed. `-MaxJobs` limits a collection for a short smoke
run. A truncated pilot cannot authorize collection.

One subprocess runs at a time and exits after each chunk. The supervisor
checks worker memory (2 GiB guard), Windows free RAM (2 GiB before a chunk,
1 GiB during one), disk space (10 GiB reserve), and a 180 second chunk timeout.
These checks reduce resource risk but cannot guarantee that Windows or native
libraries never fail. No virtual-memory or Docker setting is changed.

At the supplied states, joint position, velocity, acceleration, contacts, and
total torque including each synthetic friction scenario are checked against
the existing limits. States exceeding effort limits are removed for all
scenarios together; their source indices and removed-row counts are recorded.
At least 50% of each chunk must remain. Thus output times may have gaps, and
the output is a filtered set of offline states, not a complete motion path.
These are sampled-state checks; they do not certify contacts
between states, actuator tracking, or real-robot safety. Rejected chunks are
recorded separately and are not counted as completed training data. Three
consecutive runtime errors stop the run.

NPZ files are committed before checksum-bearing JSON completion markers.
Repeating the same command checks SHA-256 and skips completed chunks. A crash
or Ctrl+C leaves incomplete chunks to be regenerated. `progress.json`,
`manifest.json`, and per-chunk logs are stored in the output folder. A code,
model or speed change requires a new `-ResultsName` and a new pilot.

For a separate 2x experiment, use a distinct folder and rerun the pilot:

```powershell
.\scripts\run_speed_data.ps1 -Pilot -SpeedScale 2 -ResultsName friction_speed_2x_v1
.\scripts\run_speed_data.ps1 -Collect -SpeedScale 2 -ResultsName friction_speed_2x_v1
```

Check the first command's outcome before running collection. The 2x data may
be rejected by the unchanged acceleration, contact or torque limits.
