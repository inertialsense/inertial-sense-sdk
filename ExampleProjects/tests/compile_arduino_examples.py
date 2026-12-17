#!/usr/bin/env python3
"""Compiles the Arduino example sketches for an Arduino-compatible board with PlatformIO. Compile only: nothing is run.

Usage: compile_arduino_examples.py

For each sketch under 7_Embedded/Arduino it runs the sketch's ImportSdkFiles.sh with a throwaway HOME, so the SDK files
are not copied into the real ~/Arduino, then runs `pio run` for the environment in the sketch's platformio.ini. The only
thing needed on the machine is Python 3 with the venv module: PlatformIO is installed into a virtual environment
(IS_PIO_VENV, default ~/.cache/inertial-sense-sdk/pio-venv) and its board toolchains and libraries are downloaded on first
use into PLATFORMIO_CORE_DIR (default ~/.platformio), where later runs reuse them. The generated SDK copies and the
build output are removed afterwards. Linux and macOS only. Exit code 0 if every sketch compiles, 1 otherwise.
"""
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

SKETCHES = ["ReadIS", "IS-Datalogger"]
ARDUINO_DIR = Path(__file__).resolve().parent.parent / "7_Embedded" / "Arduino"
PLATFORMIO_REQUIREMENT = "platformio>=6.1,<7"


def ensure_platformio(venv: Path) -> Path:
    pio = venv / "bin" / "pio"
    if not pio.exists():
        print(f"Installing PlatformIO into {venv}")
        subprocess.run([sys.executable, "-m", "venv", str(venv)], check=True)
        subprocess.run([str(venv / "bin" / "pip"), "install", "--quiet", PLATFORMIO_REQUIREMENT], check=True)
    return pio


def compile_sketch(pio: Path, sketch: str, fake_home: Path, core_dir: str) -> bool:
    sketch_dir = ARDUINO_DIR / sketch
    env = dict(os.environ, HOME=str(fake_home), PLATFORMIO_CORE_DIR=core_dir)
    try:
        print(f"=== {sketch}: importing SDK files")
        if subprocess.run(["bash", "ImportSdkFiles.sh"], cwd=sketch_dir, env=env, stdout=subprocess.DEVNULL).returncode != 0:
            print(f"FAIL: {sketch}: ImportSdkFiles.sh failed")
            return False
        print(f"=== {sketch}: pio run")
        return subprocess.run([str(pio), "run", "-d", str(sketch_dir)], env=env).returncode == 0
    finally:
        shutil.rmtree(sketch_dir / ".pio", ignore_errors=True)
        shutil.rmtree(sketch_dir / "src", ignore_errors=True)


def main() -> int:
    if os.name == "nt":
        print("SKIP: this check runs on Linux and macOS only")
        return 0
    venv = Path(os.environ.get("IS_PIO_VENV", Path.home() / ".cache" / "inertial-sense-sdk" / "pio-venv"))
    core_dir = os.environ.get("PLATFORMIO_CORE_DIR", str(Path.home() / ".platformio"))
    pio = ensure_platformio(venv)

    failed = []
    with tempfile.TemporaryDirectory() as tmp:
        for sketch in SKETCHES:
            if not compile_sketch(pio, sketch, Path(tmp), core_dir):
                failed.append(sketch)

    if failed:
        print("FAIL: did not compile: " + ", ".join(failed))
        return 1
    print("PASS: " + ", ".join(SKETCHES) + " compile")
    return 0


if __name__ == "__main__":
    sys.exit(main())
