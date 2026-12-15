# CI and benchmarks

| Workflow | Trigger | Jobs |
|---|---|---|
| `ci.yml` | Push to `main` | Build and run CTest on Linux x86-64 (GCC and Clang) and AArch64 (GCC), Debug ASan+UBSan tests on x86-64, and Python/reference checks |
| `benchmark.yml` | Push to `main` | Measure the bundled sensor network on Linux x86-64 and AArch64 |
| `release.yml` | Normal push to `main` or a `v*` tag | Publish portable Linux x86-64, Linux AArch64, and macOS arm64 binaries |

CI and Benchmark check out the pushed tip once on each architecture. A push
containing several commits still runs one job per architecture in each workflow.
GitHub attaches the checks and artifacts to that workflow run.

CI builds a portable Release test binary with GCC on x86-64 and AArch64 and with
Clang on x86-64, then runs the full CTest suite. The suite includes the desktop
logic tests, which do not require raylib. The x86-64 GCC job also runs
`tools/check_debug_validation.sh` against the built test binary. A separate
Debug job runs `make test-sanitize` with fatal ASan and UBSan runtime checks, and
the lightweight checks job runs the Python tooling unit tests, peripheral
reference integrity, and register coverage report generation.

## Benchmark workload

`tools/bench_full_network.sh` runs `configs/networks/sensor_network.json` for
five simulated seconds, three times. Both boards use the committed sensor
firmware. The benchmark uses strict MMIO, ADC decimation 1, and 100 µs scheduler
windows.
It checks that both boards reach the simulated-time budget and that median
throughput exceeds realtime.

The workflow builds a portable Release binary with IPO, then attaches
`benchmark.json` as `benchmark-x86_64` or `benchmark-aarch64`. The report
contains wall times, simulated instruction and cycle counts, board clock rates,
the median wall time, and the realtime ratio.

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

A normal push to `main` refreshes the rolling `continuous` prerelease. A
force-push to `main` leaves existing releases intact. To create a stable
release, push a version tag:

```bash
git tag v0.2.0
git push origin v0.2.0
```

Both release types include `SHA256SUMS` alongside the binaries.
