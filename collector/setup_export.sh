#!/usr/bin/env bash
# Optional, only needed for the offline exporter on a new Linux x86_64 install.
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
export XDG_CACHE_HOME="$PWD/.cache" TMPDIR="$PWD/.cache/tmp" UV_CACHE_DIR="$PWD/.cache/uv-cache"
export UV_PYTHON_DOWNLOADS=never UV_HTTP_TIMEOUT=180
mkdir -p "$TMPDIR"
if [[ ! -x .venv/bin/python ]]; then
    /usr/bin/python3 -B -m venv --without-pip .venv
fi
uv=$(command -v uv || printf '%s' "$PWD/.cache/uv-bin")
if [[ ! -x "$uv" ]]; then
    # The stock Ubuntu ROS installation may have neither pip nor ensurepip.
    curl -fLsS --retry 3 -o .cache/uv.whl \
        https://files.pythonhosted.org/packages/f2/b3/4b9580d62e1245df52e8516cf3e404ff39cc72634d2d749d47b1dada4161/uv-0.10.4-py3-none-manylinux_2_17_x86_64.manylinux2014_x86_64.whl
    echo '82978155e571f2ac3dd57077bd746bfe41b65fa19accc3c92d1f09632cd36c63  .cache/uv.whl' | sha256sum -c
    .venv/bin/python -I -B - <<'PY'
from pathlib import Path
from zipfile import ZipFile

with ZipFile(".cache/uv.whl") as wheel:
    exe = Path(".cache/uv-bin")
    exe.write_bytes(wheel.read(next(p for p in wheel.namelist() if p.endswith("/uv"))))
    exe.chmod(0o755)
PY
fi
"$uv" pip install --python .venv/bin/python --only-binary=:all: --torch-backend cpu \
    'lerobot[dataset]==0.7.1' 'torch==2.9.1+cpu' 'torchvision==0.24.1+cpu' 'torchcodec==0.9.1'
