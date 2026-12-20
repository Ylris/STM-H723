#!/bin/sh
set -eu
cd "$(dirname "$0")"
uv run --isolated --no-project --python 3.11 --with-requirements requirements.txt --with pyinstaller python -m PyInstaller --noconfirm --windowed --name OpenSTM-H723 \
    --osx-bundle-identifier edu.openstm.h723.controller --specpath build \
    --workpath build/package --distpath build/dist "$PWD/desktop/main.py"
