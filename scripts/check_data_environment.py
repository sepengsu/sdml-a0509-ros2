"""Validate the data venv without passing quoted Python code through a shell."""
import argparse
import importlib
from importlib import metadata
from pathlib import Path
import sys


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--quiet", action="store_true")
    args = parser.parse_args()
    if sys.version_info < (3, 10):
        raise RuntimeError("Python 3.10 or newer is required")
    if sys.prefix == sys.base_prefix:
        raise RuntimeError("Use the project .venv-data interpreter")
    versions = []
    requirements = Path(__file__).with_name("requirements-data.txt")
    for line in requirements.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line or line.startswith("#"):
            continue
        name, expected = line.split("==", 1)
        actual = metadata.version(name)
        if actual != expected:
            raise RuntimeError(f"{name}: expected {expected}, found {actual}")
        importlib.import_module(name)
        versions.append(f"{name}={actual}")
    if not args.quiet:
        print(sys.executable)
        print(" ".join(versions))
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except Exception as error:
        print(f"Data environment check failed: {error}. Run -Setup.", file=sys.stderr)
        raise SystemExit(1)
