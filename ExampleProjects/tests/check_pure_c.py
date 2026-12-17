#!/usr/bin/env python3
"""Checks that a C-only example target is built as pure C99.

Usage: check_pure_c.py --source-dir DIR

Configures the example in DIR into a scratch build directory with compile_commands.json enabled, then requires that
every compiled source is a .c file, that every compile command selects -std=c99 and not a GNU dialect, and that no C++
compiler was configured. Generators that write no compile_commands.json (Visual Studio) skip the per-command checks. Exit code 0 on pass, 1 on fail.
"""
import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--source-dir", required=True, type=Path)
    args = parser.parse_args()

    with tempfile.TemporaryDirectory() as tmp:
        # The scratch directory is named "build", the name the .gitignore covers.
        build_dir = Path(tmp) / "build"
        configure = subprocess.run(["cmake", "-S", str(args.source_dir), "-B", str(build_dir), "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON"],
                                   capture_output=True, text=True)
        if configure.returncode != 0:
            print("FAIL: configure failed:\n" + configure.stderr)
            return 1

        problems = []
        commands_file = build_dir / "compile_commands.json"
        if commands_file.exists():
            commands = json.loads(commands_file.read_text())
        else:
            # Visual Studio generators do not write compile_commands.json. The configure still rejects a source that is
            # not a .c file, and the cache check below still applies, but the -std check cannot be made.
            print("NOTE: no compile_commands.json from this generator; the -std=c99 check is skipped")
            commands = []
        if commands_file.exists() and not commands:
            problems.append("no compile commands were generated")
        for entry in commands:
            source = Path(entry["file"])
            command = entry.get("command") or " ".join(entry.get("arguments", []))
            if source.suffix != ".c":
                problems.append(f"{source.name} is not a .c file")
            if "-std=c99" not in command:
                problems.append(f"{source.name} is not compiled with -std=c99")
            if "-std=gnu" in command or "-std=c++" in command:
                problems.append(f"{source.name} is compiled with a GNU or C++ dialect")

        cache = (build_dir / "CMakeCache.txt").read_text()
        if "CMAKE_CXX_COMPILER:" in cache:
            problems.append("a C++ compiler was configured; the project must declare LANGUAGES C only")

    if problems:
        print("FAIL: " + args.source_dir.name + " is not pure C99:\n  " + "\n  ".join(problems))
        return 1
    print(f"PASS: {args.source_dir.name} is pure C ({len(commands)} compile commands checked, no C++ compiler configured)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
