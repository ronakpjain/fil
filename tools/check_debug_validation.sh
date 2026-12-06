#!/usr/bin/env bash
# Run the validation gates owned by the debug/trace/test-suite layer.
#
# Register fuzzing and trace-diff fixtures are provided by their own harnesses;
# this entry point covers the debug tests, malformed-corpus tests, peripheral
# reference integrity, the documentation-derived register coverage report, and
# an optional instruction audit against real firmware.
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
fil="${FIL:-}"
tests="${FIL_TESTS:-}"
report=""
maximum_chunk=4096
audit_elfs=()

usage() {
    cat <<EOF
Usage: ${0##*/} [options]

Options:
  --fil PATH             fil executable (enables the optional instruction audit)
  --tests PATH           fil_tests executable (default: autorecord from build dirs)
  --audit-elf ELF        Audit this ELF; repeatable (requires --fil)
  --maximum-chunk N      Instruction-audit chunk size (default: 4096)
  --coverage-report FILE Write the register coverage report to FILE
  -h, --help             Show this help

The debug suite filter covers ITM/SWO, rich watchpoints, scripted peers, and
malformed ELF/config corpora. Peripheral reference integrity always runs.
EOF
}

while (($#)); do
    case "$1" in
        --fil) fil="${2:?--fil requires a value}"; shift 2 ;;
        --tests) tests="${2:?--tests requires a value}"; shift 2 ;;
        --audit-elf) audit_elfs+=("${2:?--audit-elf requires a value}"); shift 2 ;;
        --maximum-chunk) maximum_chunk="${2:?--maximum-chunk requires a value}"; shift 2 ;;
        --coverage-report) report="${2:?--coverage-report requires a value}"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "${0##*/}: unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
done

if [[ -z $tests ]]; then
    for candidate in "$root/build/tests/fil_tests" \
                     "$root/build-cmake-off-check/tests/fil_tests"; do
        if [[ -x $candidate ]]; then tests=$candidate; break; fi
    done
fi

if [[ -n $tests ]]; then
    if [[ ! -x $tests ]]; then
        echo "test executable is not runnable: $tests" >&2
        exit 2
    fi
    echo "== debug and malformed-corpus tests"
    "$tests" --gtest_brief=1 \
        --gtest_filter='ItmTest.*:RichWatchpointTest.*:ScriptedPeerTest.*:ElfLoaderTest.RejectsMalformed*:ConfigTest.RejectsMalformed*'
else
    echo "== debug tests skipped (no fil_tests executable found)"
fi

echo "== peripheral coverage references"
bash "$root/tools/check_peripheral_coverage.sh"

echo "== documentation-derived register coverage"
if [[ -n $report ]]; then
    "$root/tools/report_register_coverage.py" --output "$report"
    echo "wrote $report"
else
    "$root/tools/report_register_coverage.py"
fi

if ((${#audit_elfs[@]})); then
    if [[ -z $fil ]]; then
        echo "instruction audit requires --fil" >&2
        exit 2
    fi
    echo "== instruction audit"
    bash "$root/tools/audit_instructions.sh" --fil "$fil" \
        --maximum-chunk "$maximum_chunk" "${audit_elfs[@]}"
fi
