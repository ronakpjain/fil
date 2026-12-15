#!/usr/bin/env bash
# Install APT packages without refreshing package lists when they still work.
# Fall back to apt-get update once if the cached lists cannot satisfy the request.
set -euo pipefail

if (($# == 0)); then
    echo "Usage: ${0##*/} PACKAGE..." >&2
    exit 2
fi

install_packages() {
    sudo env DEBIAN_FRONTEND=noninteractive apt-get install -y "$@"
}

if ! install_packages "$@"; then
    echo "APT install failed with existing package lists; updating and retrying." >&2
    sudo apt-get update
    install_packages "$@"
fi
