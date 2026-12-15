# CI and benchmarks

| Workflow | Trigger | Jobs |
|---|---|---|
| `ci.yml` | Pull request or push to `ci/**`; called by `release.yml` on pushes to `master` | Linux x86-64 (GCC and Clang), AArch64 (GCC), Debug ASan+UBSan on x86-64, and Python/reference checks |
| `benchmark.yml` | Called by `release.yml` on normal pushes to `master` | Measure the bundled sensor network on Linux x86-64 and AArch64 |
| `release.yml` | Normal push to `master` or a `v*` tag | On `master`, run CI, build macOS arm64, publish the tested Linux binaries, and benchmark normal pushes; on `v*` tags, build and publish all three binaries |

CI and Release test the tip of each push, even when it contains several commits.
GitHub attaches the checks and artifacts to that workflow run.

CI builds a portable Release test binary with GCC on x86-64 and AArch64 and with
Clang on x86-64, then runs the full CTest suite. The suite includes the desktop
logic tests, which do not require raylib. The x86-64 GCC job also runs
`tools/check_debug_validation.sh` against the built test binary. A separate
Debug job runs `make test-sanitize` with fatal ASan and UBSan runtime checks, and
the lightweight checks job runs the Python tooling unit tests, peripheral
reference integrity, and register coverage report generation. Changes limited
to documentation (`docs/`, Markdown files, or `Doxyfile`) run only the checks
job: reference documentation validation still runs, while C++ builds and
releases are skipped.

Before packaging, `tools/check_release_binary.py` verifies the CMake cache,
production compile commands, and linked binary: Release optimization and IPO
flags, portable CPU settings, and no sanitizer, PGO, or test instrumentation.

## Benchmark workload

`tools/bench_full_network.sh` runs `configs/networks/sensor_network.json` for
five simulated seconds, three times. Both boards use the committed sensor
firmware. The benchmark uses strict MMIO, ADC decimation 1, and 100 µs scheduler
windows.
It checks that both boards reach the simulated-time budget and that median
throughput exceeds realtime.

On normal pushes to `master`, the reusable `ci.yml` workflow builds and tests each
portable Linux Release binary once with GCC and IPO. Its tested
`fil-linux-x86_64` and `fil-linux-aarch64` binaries are packaged unstripped and
uploaded for the same workflow run; `release.yml` does not rebuild Linux.
`release.yml` builds only the macOS arm64 binary on `master`, and version tags
build all three platforms without running the Linux CI jobs. The reusable
`benchmark.yml` workflow downloads the same-run Linux artifacts and benchmarks
them without recompiling, then attaches `benchmark.json` as `benchmark-x86_64`
or `benchmark-aarch64`. The report contains wall times, simulated instruction
and cycle counts, board clock rates, the median wall time, and the realtime
ratio. The benchmark job is independent of publishing: a benchmark failure
fails the workflow run without blocking the release publish job. Version tags
publish releases without running the benchmark, and force-pushes to `master` leave both releases and benchmarks skipped while CI
still tests the tip.

Reproduce the measurement locally:

```bash
cmake -S . -B build-bench -DCMAKE_BUILD_TYPE=Release \
  -DFIL_BUILD_TESTS=OFF -DFIL_BUILD_DOCS=OFF -DFIL_ENABLE_NATIVE=OFF
cmake --build build-bench --parallel
tools/bench_full_network.sh --binary build-bench/fil --json-output benchmark.json
```

Use `--network` and `--expect-boards` for a different topology, or
`--reference-binary` for a matched comparison against another build. See
[Performance](performance.md) for timing controls and local profiling.

## Releases

A normal push to `master` refreshes the rolling `continuous` prerelease. A
force-push to `master` leaves existing releases intact. To create a stable
release, push a version tag:

```bash
git tag v0.2.0
git push origin v0.2.0
```

Both release types include `SHA256SUMS` alongside the binaries. Packaging copies
`build/fil` without stripping it, so the published Linux binaries are the exact
unstripped binaries measured by the benchmark.
