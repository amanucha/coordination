#!/usr/bin/env bash
# Fidelity check: every file that came from rotorpy_coordination (tag rotorpy-baseline)
# must be byte-identical. The Isaac port may only ADD new files.
set -euo pipefail
cd "$(git rev-parse --show-toplevel)"
changed=$(git diff --name-status --diff-filter=MDRT rotorpy-baseline -- rotorpy/)
if [ -n "$changed" ]; then
  echo "FAIL: original rotorpy files were modified/deleted:"; echo "$changed"; exit 1
fi
untracked=$(git ls-files --others --exclude-standard -- rotorpy/)
if [ -n "$untracked" ]; then
  echo "WARNING: untracked files under rotorpy/ (could shadow modules, review them):"; echo "$untracked"
fi
echo "OK: all original files under rotorpy/ are identical to rotorpy-baseline ($(git rev-parse --short rotorpy-baseline))."
echo "Added files:"; git diff --name-only --diff-filter=A rotorpy-baseline -- rotorpy/ | sed 's/^/  + /'
