"""PowerShell entry point for the separate friction-engine v2 pipeline."""
import os
os.environ["OPENBLAS_NUM_THREADS"]="1"
os.environ["OMP_NUM_THREADS"]="1"
from friction_v2.cli import main

if __name__=="__main__":
    import sys
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print("Stopped. Rerun the same stage to resume checksum-verified completed work.",flush=True)
        raise SystemExit(130)
