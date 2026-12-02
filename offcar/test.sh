#!/usr/bin/env bash
# The off-car services' tests, each in its own process (both have a service.py and a logs.py).
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
py=${PYTHON:-$(dirname "$here")/.host_runtime/linux-x86_64/shared/venv/bin/python}
for d in nnlc_trainer scorecard; do (cd "$here/$d" && "$py" -m pytest -q -p no:cacheprovider .); done
