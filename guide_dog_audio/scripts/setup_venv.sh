#!/bin/bash
# Creates <workspace>/venv with the pinned packages from requirements.txt
# (gTTS for tts_node, unitree_webrtc_connect for go2_rtc_keepalive). Needs internet
# (PyPI) and a Python >= 3.10: PYTHON=..., default pyenv's 3.11.9.
# Usage: src/guide_dog_audio/scripts/setup_venv.sh
# Re-running it on an existing venv installs what changed in requirements.txt.
# --no-deps: requirements.txt pins the whole venv, dependencies included
# (unitree_webrtc_connect declares pyaudio and opencv-python, which are not used).
set -e
PKG_DIR="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
WS="$(cd "$PKG_DIR/../.." && pwd)"
VENV="$WS/venv"
PY="${PYTHON:-$HOME/.pyenv/versions/3.11.9/bin/python3.11}"
if [[ ! -x "$PY" ]]; then
    echo "Python not found: $PY (set PYTHON to a Python >= 3.10)" >&2
    exit 1
fi
"$PY" -m venv "$VENV"
touch "$VENV/COLCON_IGNORE"   # keep colcon from crawling site-packages
"$VENV/bin/python" -m pip install --upgrade pip
"$VENV/bin/python" -m pip install --no-deps -r "$PKG_DIR/requirements.txt"
"$VENV/bin/python" -c "import gtts, unitree_webrtc_connect.webrtc_driver; print('venv ok:', '$VENV')"
