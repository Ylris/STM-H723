#!/bin/zsh
set -e
cd "${0:A:h}"
export PATH="/opt/homebrew/bin:/usr/local/bin:$HOME/.local/bin:$PATH"
if [[ -x .venv/bin/python ]]; then
    exec .venv/bin/python desktop/main.py
fi
exec uv run --no-project --python 3.11 --with-requirements requirements.txt python desktop/main.py
