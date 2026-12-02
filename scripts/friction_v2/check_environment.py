import argparse
from importlib import import_module,metadata
from pathlib import Path
import sys

if __name__=="__main__":
    parser=argparse.ArgumentParser(); parser.add_argument("--quiet",action="store_true"); args=parser.parse_args()
    try:
        if sys.prefix==sys.base_prefix: raise RuntimeError("Use .venv-friction")
        versions=[]
        for line in (Path(__file__).parents[1]/"requirements-friction.txt").read_text().splitlines():
            name,expected=line.split("==")
            if metadata.version(name)!=expected: raise RuntimeError(f"{name} version differs")
            import_module(name); versions.append(f"{name}={expected}")
        if not args.quiet: print(sys.executable); print(" ".join(versions))
    except Exception as error:
        print(f"Friction environment check failed: {error}",file=sys.stderr); raise SystemExit(1)
