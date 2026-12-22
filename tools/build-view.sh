#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
ue="${UE_ROOT:-$root/../xovium/simulation/unreal-engine/engine}"
project="$root/viewer/XoviumView.uproject"
if [[ ! -x "$ue/Engine/Binaries/Linux/UnrealEditor" ]]; then
    echo "Set UE_ROOT to a Linux UE 5.6 installation containing Engine/." >&2
    exit 1
fi
python3 "$root/tools/model.py" "$root/models/cessna.xovmodel" --geometry "$root/viewer/Content/Cessna.json"
exec bash "$ue/Engine/Build/BatchFiles/Linux/Build.sh" XoviumViewEditor Linux Development "$project" \
    -WaitMutex -NoHotReloadFromIDE -NoUBA -NoUBALocal "-MaxParallelActions=${JOBS:-4}"
