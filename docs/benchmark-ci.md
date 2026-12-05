# Benchmark CI

Every commit is built and benchmarked on **x86_64** (`ubuntu-24.04`) and
**aarch64** (`ubuntu-24.04-arm`). Releases ship portable binaries for
Linux x86_64/aarch64 and macOS arm64.

## Workflows

| Workflow | Trigger | Purpose |
|---|---|---|
| `ci.yml` | push to `main`, PRs, manual | Build + `ctest` on both archs (Release, portable) |
| `benchmark.yml` | push to `main`, PRs, manual | Full real-firmware network benchmark, one JSONL row per (commit, arch) |
| `release.yml` | push to `main`, tag `v*` | Portable `fil` binaries + `SHA256SUMS` on a GitHub Release |
| `commit-status.yml` | CI/Benchmark completion, manual | Mirror per-architecture results onto each tested commit SHA |

Both CI and Benchmark enumerate every newly pushed commit on `main`, or every
commit in a PR, and create a separate job per commit and architecture. Manual
runs accept an optional `since` SHA (inclusive) to backfill through the selected
branch tip; without it, they test only the tip. The 256-job matrix limit allows
up to 128 commits per run; larger ranges fail explicitly.

Benchmark jobs check out each selected commit in an isolated worktree, build it
directly, and use the workflow revision's firmware-fetch, network-generation,
and measurement scripts. No separate history-sweep driver is used.

To backfill a recent range, check out the published tip and use a starting
commit that is already on that branch. For example, to benchmark the latest
ten commits on `main`:

```bash
gh workflow run benchmark.yml --ref main -f since="$(git rev-parse origin/main~9)"
```

CI statuses and benchmark rows are keyed by the SHA that was tested. Rewriting
commit subjects changes those SHAs without changing the source trees; existing
results still describe their original commits. Publishing rewritten history
can also exceed the matrix limit because the workflows see the rewritten
commits as new.

Only non-PR runs on `main` publish to `benchmark-data`. Each artifact has a
unique commit/architecture name. Publishing merges rows by commit and
architecture, retains an existing success over a failed retry, and retries
against the latest branch tip if another run publishes concurrently. Available
rows are published even if another benchmark job fails.

GitHub natively attaches matrix checks to the workflow tip, not each matrix
SHA. `commit-status.yml` mirrors completed main-branch jobs as `CI / <arch>`
and `Benchmark / <arch>` statuses on the tested commits, so the commit list
shows their own status icons with links to the corresponding jobs. It does
not execute code or artifacts from the source run and rejects PR runs.
To import an older run, or show a snapshot of its currently running jobs:

```bash
gh workflow run commit-status.yml --ref main -f run-id=<run-id>
```

Completion updates these statuses automatically; manual snapshots of queued
or running jobs appear pending.

## Benchmark workload

`tools/bench_full_network.sh` runs the six-board `per_vehicle` network for
5000 ms simulated time by default (`--strict-mmio --adc-decimation 1
--cross-board-window-ns 100000`), 3 reps, and reports the median wall time,
`instructions`, `cycles`, per-board clocks, and throughput. Published
measurements can be compared across commits with the same firmware and settings.

Builds are **Release + IPO, `FIL_ENABLE_NATIVE=OFF`** (portable). Host tuning is
deliberately off so numbers stay comparable across runners and years; the
compiler version and the benchmark's included CLI flags are recorded in the
result.

## Firmware provenance

Board ELFs come from the `PurdueElectricRacing/monorepo` **Build Firmware**
workflow artifacts (`firmware-master-*`), resolved by
`tools/fetch_per_firmware.sh`:

- `latest` — the most recent non-expired master artifact.
- `contemporary <date>` — the newest non-expired artifact with
  `created_at <= date`; if every older artifact has expired (GitHub keeps
  master artifacts 90 days), the oldest available artifact is used and the
  row records `"firmware_provenance": "fallback-oldest"`.

Each matrix job resolves and downloads the firmware artifact for that
commit's committer date.

`tools/make_ci_network.py` generates a network config from **that commit's
own** `configs/` templates with only the `elf`/`mcu` paths repointed at
absolute locations, so each era is benchmarked under its own schema, bus
names, and scheduling defaults. Boards missing from the artifact are dropped
(and recorded); a commit with zero runnable boards is recorded as failed,
not retried forever.

## Era compatibility

`bench_full_network.sh` probes each binary and adapts:

- `run-network` vs `run` command name,
- `--duration-ms` vs `--duration`, `--max-instructions` vs `--instruction-budget`,
- optional `--quantum`, `--strict-mmio`, `--adc-decimation 1`,
  `--cross-board-window-ns` (omitted when the binary predates them).

Validation requires the simulated counters and a time-budget stop. Era
mismatches (board count, missing clock reports, clock rate changes, stop
reasons) are fatal in strict benchmark validation and warnings in `--lenient`
mode, which CI uses so it can measure historical binaries. The firmware clock
check requires all boards to agree (`--expect-hz` opts into an absolute value).
Current PER firmware runs at 16 MHz HSE, which is recorded in
`clocks_hz` rather than rejected. The probe results, warnings, and clocks
are all part of the machine-readable output (`--json-output`).

The driver tries `--lenient` with strict MMIO first, then retries with lenient
MMIO; both attempts are recorded. Unbuildable commits, unparseable outputs,
and genuine emulation gaps (e.g. an instruction the old fil never
implemented) become `build_failed`/`bench_failed` rows with reasons — one bad
era never cancels other matrix jobs. Reruns replace the corresponding recorded
row, except that a failed retry never overwrites a successful measurement.

## History (`benchmark-data` branch)

`results/x86_64.jsonl` and `results/aarch64.jsonl`, one object per line:

```json
{"fil_sha": "...", "fil_date": "...", "arch": "x86_64", "os": "linux",
 "per_sha": "...", "per_artifact": "firmware-master-abc1234",
 "firmware_provenance": "exact",
 "status": "success", "attempts": [...],
 "bench": {"median_wall_s": "0.512", "throughput_x": "9.766",
           "instructions": ["194032368", ...], "clocks_hz": {...},
           "included_flags": [...], "warnings": [...], ...}}
```

Query it locally, e.g. median wall over time:

```bash
git clone --branch benchmark-data <repo> bench-data
python3 -c "
import json
for line in open('bench-data/results/x86_64.jsonl'):
    r = json.loads(line)
    if r.get('status') == 'success':
        print(r['fil_date'][:10], r['fil_sha'][:7],
              r['bench']['median_wall_s'], r['per_artifact'][-7:])
"
```

## Releases

Every push to `main` refreshes a rolling **`continuous`** pre-release with
portable `fil` binaries for the latest commit (`fil-linux-x86_64`,
`fil-linux-aarch64`, `fil-macos-arm64`, plus `SHA256SUMS`). Cut a stable
version any time with:

```bash
git tag v0.2.0 && git push origin v0.2.0
```

which publishes a non-prerelease `v0.2.0` release instead. There is no macOS
Intel runner; Intel Macs can run the arm64 binary under Rosetta or build
from source.
