#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"

if ! python3 -c 'import sys; assert sys.version_info >= (3, 11)' >/dev/null 2>&1; then
    echo 'Python 3.11 or newer is required.' >&2
    exit 1
fi

if [[ ! -x .venv/bin/python ]]; then
    if ! python3 -m venv .venv; then
        echo 'Could not create the virtual environment. Install python3-venv: sudo apt install python3-venv' >&2
        exit 1
    fi
fi

if ! .venv/bin/python -c 'import tomllib, paramiko' >/dev/null 2>&1; then
    .venv/bin/python -m pip install -r requirements.txt
fi

exec .venv/bin/python main.py "$@"
