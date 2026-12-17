#!/usr/bin/env python3
"""Test: ExampleProjects/CMakeLists.txt rejects an example directory that is neither built nor excluded.

Creates a throwaway directory containing a CMakeLists.txt inside ExampleProjects, configures the examples into a scratch
build tree and expects the configure to FAIL with the guard's message. The throwaway directory is always removed. A second
configure without it must succeed, so the failure is attributable to the guard and not to the environment.

Usage: examples_registration_guard.py [--examples-dir DIR]
Exit code 0 on pass, 1 on fail.
"""
import argparse
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

GUARD_MESSAGE = "is not in IS_EXAMPLE_DIRS or IS_EXAMPLE_DIRS_EXCLUDED"
ROGUE_NAME = "99_Rogue_Guard_Test"


def configure(examples_dir: Path, scratch: Path) -> subprocess.CompletedProcess:
    # The scratch build directory must be named "build": the SDK library is built into <sdk>/<build dir name>, and
    # "build" is the gitignored name.
    build_dir = scratch / "build"
    return subprocess.run(["cmake", "-S", str(examples_dir), "-B", str(build_dir)], capture_output=True, text=True)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--examples-dir", type=Path, default=Path(__file__).resolve().parent.parent)
    args = parser.parse_args()
    examples_dir = args.examples_dir.resolve()
    rogue = examples_dir / ROGUE_NAME / "Example"

    with tempfile.TemporaryDirectory() as tmp:
        scratch = Path(tmp)
        try:
            baseline = configure(examples_dir, scratch / "ok")
            if baseline.returncode != 0:
                print("FAIL: baseline configure (no rogue directory) failed:\n" + baseline.stderr)
                return 1

            rogue.mkdir(parents=True)
            (rogue / "CMakeLists.txt").write_text("project(RogueGuardTest)\n")
            rejected = configure(examples_dir, scratch / "rogue")
        finally:
            shutil.rmtree(examples_dir / ROGUE_NAME, ignore_errors=True)

    if rejected.returncode == 0:
        print("FAIL: configure succeeded although an unregistered example directory exists")
        return 1
    if GUARD_MESSAGE not in " ".join(rejected.stderr.split()):
        print("FAIL: configure failed, but not with the guard message:\n" + rejected.stderr)
        return 1
    print("PASS: unregistered example directory is rejected by the configure guard")
    return 0


if __name__ == "__main__":
    sys.exit(main())
