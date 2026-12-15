#!/usr/bin/env python3
"""Verify that a built fil binary has production flags and no test instrumentation.

CI shares the tested GCC Release fil binary with release packaging and the
benchmark. That build enables tests in the same CMake tree, so check the
recorded configuration, every production translation unit's compile command,
and the linked binary before the binary can be published or benchmarked.
"""

from __future__ import annotations

import argparse
import json
import re
import shlex
import shutil
import subprocess
import sys
from pathlib import Path

CACHE_EXPECTED = {
    "CMAKE_BUILD_TYPE": "Release",
    "FIL_ENABLE_IPO": "ON",
    "FIL_ENABLE_NATIVE": "OFF",
    "FIL_ENABLE_ASAN": "OFF",
    "FIL_ENABLE_UBSAN": "OFF",
    "FIL_PGO_GENERATE": "OFF",
    "FIL_PGO_PROFILE": "",
}

FORBIDDEN_FLAG_PREFIXES = (
    "-fsanitize",
    "-fprofile",
    "-fcoverage",
    "--coverage",
    "-ftest-coverage",
)
FORBIDDEN_FLAG_VALUES = {
    "-march=native",
    "-mcpu=native",
    "-mtune=native",
}
FORBIDDEN_DEFINITION = re.compile(
    r"(FIL_SOURCE_DIR|GTEST|GOOGLETEST|FIL_TEST|UNIT_TEST|FIL_TESTING)", re.IGNORECASE
)
FORBIDDEN_BINARY_SYMBOL = re.compile(
    r"(__asan_|__ubsan_|__tsan_|__gcov_|__llvm_profile_|__llvm_cov|gtest|_ZN7testing)"
)
FORBIDDEN_LIBRARY = re.compile(
    r"(libasan|libubsan|libtsan|libgtest|libgmock|libgcov|libclang_rt\.(asan|ubsan|profile))"
)
PRODUCTION_TARGET = re.compile(r"CMakeFiles/(fil|fil_core)\.dir/")


def read_cache(path: Path) -> dict[str, str]:
    values: dict[str, str] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        if not line or line.startswith(("#", "//")) or "=" not in line:
            continue
        key_and_type, value = line.split("=", 1)
        key = key_and_type.split(":", 1)[0]
        values[key] = value
    return values


def command_tokens(entry: dict) -> list[str]:
    if "arguments" in entry:
        return [str(arg) for arg in entry["arguments"]]
    command = entry.get("command")
    if not command:
        raise ValueError(f"compile command has no command/arguments: {entry}")
    return shlex.split(command)


def check_binary(binary: Path) -> None:
    if not binary.is_file():
        raise ValueError(f"missing binary: {binary}")

    if shutil.which("ldd"):
        libraries = subprocess.run(["ldd", str(binary)], check=False, capture_output=True, text=True)
        library_output = libraries.stdout + libraries.stderr
    elif shutil.which("otool"):
        libraries = subprocess.run(["otool", "-L", str(binary)], check=True, capture_output=True, text=True)
        library_output = libraries.stdout
    else:
        raise ValueError("neither ldd nor otool is available to inspect binary libraries")
    bad_library = FORBIDDEN_LIBRARY.search(library_output)
    if bad_library:
        raise ValueError(f"binary links instrumentation/testing library {bad_library.group(0)!r}")

    if not shutil.which("nm"):
        raise ValueError("nm is required to inspect binary symbols")
    nm = subprocess.run(["nm", str(binary)], check=True, capture_output=True)
    symbols = nm.stdout.decode("utf-8", errors="replace")
    bad_symbol = FORBIDDEN_BINARY_SYMBOL.search(symbols)
    if bad_symbol:
        raise ValueError(f"binary contains instrumentation/testing symbol {bad_symbol.group(0)!r}")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path, required=True, help="fil executable")
    parser.add_argument("--build-dir", type=Path, required=True, help="CMake build directory")
    args = parser.parse_args()

    cache = read_cache(args.build_dir / "CMakeCache.txt")
    for key, expected in CACHE_EXPECTED.items():
        actual = cache.get(key)
        if actual != expected:
            raise ValueError(f"CMakeCache {key} is {actual!r}, expected {expected!r}")

    database = json.loads((args.build_dir / "compile_commands.json").read_text(encoding="utf-8"))
    production = []
    for entry in database:
        probe = entry.get("output", "") + " " + entry.get("command", "")
        if PRODUCTION_TARGET.search(probe):
            production.append(entry)
    if not production:
        raise ValueError("no fil/fil_core compile commands found")

    files = set()
    for entry in production:
        source = Path(entry["file"])
        files.add(source.name)
        tokens = command_tokens(entry)
        if "-O3" not in tokens or "-DNDEBUG" not in tokens:
            raise ValueError(f"{source}: missing Release flags (-O3 -DNDEBUG)")
        if not any(token == "-flto" or token.startswith("-flto=") for token in tokens):
            raise ValueError(f"{source}: missing IPO/LTO compile flag")
        for token in tokens:
            if token in FORBIDDEN_FLAG_VALUES or token.startswith(FORBIDDEN_FLAG_PREFIXES):
                raise ValueError(f"{source}: forbidden production flag {token!r}")
            if token.startswith("-D") and FORBIDDEN_DEFINITION.search(token):
                raise ValueError(f"{source}: testing definition in production compile: {token!r}")
            lowered = token.lower()
            if "gtest" in lowered or "googletest" in lowered or "gmock" in lowered:
                raise ValueError(f"{source}: test include/library in production compile: {token!r}")
    if "main.cpp" not in files:
        raise ValueError("production compile commands do not include src/main.cpp")

    check_binary(args.binary)
    print(
        f"Verified production Release+IPO portable flags and no test instrumentation "
        f"for {len(production)} translation units and {args.binary}"
    )
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as error:
        print(f"check_release_binary: {error}", file=sys.stderr)
        sys.exit(1)
