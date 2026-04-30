#!/bin/bash
# do_build.sh -- do platform CI entry point for pnc
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
echo "[do_build] Initializing git submodules..."
git -C "${REPO_ROOT}" submodule update --init --recursive
exec "${REPO_ROOT}/modules/devops/src/build/do_build.sh" "$@"
