#!/usr/bin/env bash
# Classify whether a commit range changes only documentation. Documentation-only
# changes keep the reference checks running but skip C++ builds and releases.
set -euo pipefail

base=${1:-}
head=${2:-}
docs_only=false

nonzero_sha='^[0-9a-f]{40}$'
all_zero_sha='^0+$'
if [[ -n $base && -n $head ]] &&
   [[ $base =~ $nonzero_sha && $head =~ $nonzero_sha ]] &&
   ! [[ $base =~ $all_zero_sha ]] &&
   git cat-file -e "${base}^{commit}" 2>/dev/null &&
   git cat-file -e "${head}^{commit}" 2>/dev/null; then
    changed=$(git diff --name-only "$base" "$head")
    if [[ -n $changed ]]; then
        docs_only=true
        while IFS= read -r path; do
            case "$path" in
                docs/*|*.md|Doxyfile) ;;
                *)
                    docs_only=false
                    break
                    ;;
            esac
        done <<< "$changed"
    fi
fi

if [[ -n ${GITHUB_OUTPUT:-} ]]; then
    printf 'docs_only=%s\n' "$docs_only" >> "$GITHUB_OUTPUT"
else
    printf '%s\n' "$docs_only"
fi
