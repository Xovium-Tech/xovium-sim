#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "$0")" && pwd)"
view=0
for arg in "$@"; do
    case "$arg" in
        -h|--help) exec python3 "$root/tools/run.py" --help ;;
        --unreal|--nullrhi|--offscreen) view=1 ;;
    esac
done
build="${PX4_BUILD:-$root/../xovium/px4/source/build/px4_sitl_default}"
cmake -S "$root" -B "$root/build" -DCMAKE_BUILD_TYPE=Release -DPX4_BUILD="$build"
cmake --build "$root/build" --target xovium-sim -j "${JOBS:-4}"
if (( view )); then
    "$root/tools/build-view.sh"
fi
exec python3 "$root/tools/run.py" "$@"
