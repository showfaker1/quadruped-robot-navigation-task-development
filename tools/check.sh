#!/usr/bin/env bash
# Runs against source and temporary test fixtures only. It never launches ROS nodes.
set -euo pipefail
cd -- "$(dirname -- "$(realpath -e -- "$0")")/.."
export PYTHONDONTWRITEBYTECODE=1
python3 -B tools/verify_source.py
while IFS= read -r -d '' script; do
    bash -n "$script"
done < <(find cli localization mapping navigation -type f \( -name '*.sh' -o -name lite3 \) -print0)
bash cli/lite3 --help >/dev/null
python3 -B -m unittest discover -s cli/tests
python3 -B navigation/continuous/tests/test_handoff.py
python3 -B navigation/dynamic/tests/test_ground.py
