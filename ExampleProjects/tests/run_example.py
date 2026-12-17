#!/usr/bin/env python3
"""Runs an example executable and checks its standard output against an expected-output file.

Usage: run_example.py --exe PATH --expected FILE [--timeout SECONDS] [-- ARG...]

The executable is run with the given arguments, and its standard output must equal the contents of the expected file
exactly, apart from carriage returns. Exit code 0 on pass, 1 on fail.
"""
import argparse
import subprocess
import sys
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--exe", required=True, type=Path)
    parser.add_argument("--expected", required=True, type=Path)
    parser.add_argument("--timeout", type=float, default=30.0)
    parser.add_argument("args", nargs="*")
    args = parser.parse_args()

    try:
        result = subprocess.run([str(args.exe)] + args.args, capture_output=True, timeout=args.timeout)
    except subprocess.TimeoutExpired:
        print(f"FAIL: {args.exe.name} did not finish within {args.timeout} s")
        return 1

    if result.returncode != 0:
        print(f"FAIL: {args.exe.name} exited with {result.returncode}\n{result.stderr.decode(errors='replace')}")
        return 1

    # Carriage returns are dropped on both sides: an example that prints "\r\n" is written by the Windows C runtime as
    # "\r\r\n", which would otherwise read as two line breaks.
    expected = args.expected.read_bytes().decode(errors="replace").replace("\r", "").split("\n")
    actual = result.stdout.decode(errors="replace").replace("\r", "").split("\n")
    if actual != expected:
        print(f"FAIL: output of {args.exe.name} differs from {args.expected.name}")
        for number, (want, got) in enumerate(zip(expected, actual), start=1):
            if want != got:
                print(f"  line {number}: expected {want!r}\n  line {number}:      got {got!r}")
                break
        else:
            print(f"  expected {len(expected)} lines, got {len(actual)}")
        return 1

    print(f"PASS: {args.exe.name} output matches {args.expected.name} ({len(expected)} lines)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
