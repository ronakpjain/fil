#!/usr/bin/env python3
"""Check the Linux GCC binary before sharing it with benchmarks and releases."""

import json
import re
import shlex
import subprocess
import sys
from pathlib import Path


def check(build: Path) -> None:
    # Tests share this CMake tree. Inspect only the executable and its core library.
    targets = set()
    for entry in json.loads((build / "compile_commands.json").read_text()):
        command = entry["command"]
        match = re.search(r"CMakeFiles/(fil|fil_core)\.dir/", command)
        if not match:
            continue
        targets.add(match[1])
        flags = shlex.split(command)
        if not {"-O3", "-DNDEBUG"}.issubset(flags) or not any(f.startswith("-flto") for f in flags):
            sys.exit(f"{entry['file']}: expected Release optimization and LTO")
        for flag in flags:
            if flag in {"-march=native", "-mcpu=native", "-mtune=native"} or flag.startswith(
                ("-fsanitize", "-fprofile", "-fcoverage", "--coverage", "-ftest-coverage", "-DGTEST", "-DFIL_TEST")
            ):
                sys.exit(f"{entry['file']}: unexpected release flag {flag}")
    if targets != {"fil", "fil_core"}:
        sys.exit("Missing production compile commands")

    symbols = subprocess.check_output(["nm", build / "fil"], text=True, errors="replace")
    if re.search(r"__asan_|__ubsan_|__tsan_|__gcov_|__llvm_profile_|gtest|_ZN7testing", symbols):
        sys.exit("Release binary contains instrumentation or GoogleTest symbols")


if __name__ == "__main__":
    check(Path(sys.argv[1]))
