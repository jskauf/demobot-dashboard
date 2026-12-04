#!/bin/sh
# Run as the dashboard service user. An optional directory can supply offline
# wheels and the model ZIP instead of downloading them on BotBox.
set -eu
root=$(CDPATH='' cd -- "$(dirname -- "$0")" && pwd)
assets=${1:-}
name=vosk-model-small-en-us-0.15
model_root="$HOME/.local/share/botbox-voice"
venv="$root/.voice-venv"
command -v arecord >/dev/null
mkdir -p "$model_root"
python3 -m venv --system-site-packages "$venv"
if [ -n "$assets" ]; then
    "$venv/bin/python" -m pip install --no-index --find-links "$assets/wheels" vosk==0.3.45
else
    "$venv/bin/python" -m pip install vosk==0.3.45
fi
if [ ! -s "$model_root/$name/am/final.mdl" ]; then
    stage=$(mktemp -d "$model_root/install.XXXXXXXX")
    trap 'rm -rf -- "$stage"' EXIT
    archive="$assets/$name.zip"
    if [ -z "$assets" ]; then
        archive="$stage/model.zip"
        curl --fail --location --retry 2 --output "$archive" "https://alphacephei.com/vosk/models/$name.zip"
    fi
    printf '%s  %s\n' 30f26242c4eb449f948e42cb302dd7a686cb29a3423a8367f99ff41780942498 "$archive" | sha256sum --check --status
    "$venv/bin/python" -m zipfile -e "$archive" "$stage"
    mv -T "$stage/$name" "$model_root/$name"
fi
"$venv/bin/python" -c 'from vosk import Model, SetLogLevel; import sys; SetLogLevel(-1); Model(sys.argv[1]); print("BotBox speech model ready")' "$model_root/$name"
