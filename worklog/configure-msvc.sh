#!/usr/bin/env bash
set -euo pipefail
export PATH="/c/Program Files/CMake/bin:/c/Program Files/7-Zip:/usr/bin:/bin:$PATH"
cd /c/Users/futur/git/openmw-vr
echo "branch=$(git rev-parse --abbrev-ref HEAD)"
echo "cmake=$(cmake --version | sed -n '1p')"
echo "7z=$(command -v 7z)"
CI/before_script.msvc.sh -k -p Win64 -v 2022 -V
