#!/usr/bin/env bash
# Look at v0.17 in the running game (software Vulkan). The game opens its window
# at 80% of the screen, so a 2000x1125 screen gives 1600x900 pictures.
#   v017.sh OUT SLOTS SCRIPT.json...
# Every script gets its own directory below OUT. SLOTS is a directory with
# save slots (scenarios demo-cities / citymap-build); all of them are installed
# before the script starts. NATIVE overrides the game binary.
set -euo pipefail

if [[ ${1:-} == --run-private ]]; then
    native=$2 shots=$3 slots=$4 script=$5
    display=${DISPLAY#:}
    read -r xpid < "/tmp/.X${display%%.*}-lock"
    [[ $(ps -p "$xpid" -o comm=) == Xvfb ]]
    # The app wants an empty save directory. Hold its window back until the
    # slots are in place.
    kill -STOP "$xpid"
    trap 'kill -CONT "$xpid"' EXIT
    "$native" --script "$script" --exit-after-script --save-dir "$shots" &
    pid=$!
    trap 'kill -CONT "$xpid" 2>/dev/null || true; kill "$pid" 2>/dev/null || true' EXIT
    while [[ ! -f $shots/.egregoria-run ]]; do
        kill -0 "$pid"
        sleep 0.05
    done
    find "$slots" -mindepth 1 -maxdepth 1 \( -name '*.zip' -o -name '*.json' \) -exec cp -rt "$shots" -- {} +
    kill -CONT "$xpid"
    wait "$pid"
    trap - EXIT
    exit
fi

if [[ $# -lt 3 ]]; then
    sed -n '4,7s/^# *//p' "$0" >&2
    exit 2
fi
out=$(realpath -m -- "$1")
slots=$(realpath -- "$2")
shift 2
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
native=$(realpath -- "${NATIVE:-${CARGO_TARGET_DIR:-target}/release/native_app}")
failed=0
for script; do
    name=$(basename -- "$script" .json)
    root=$out/$name
    mkdir -p -- "$root"
    if [[ -n $(find "$root" -mindepth 1 -maxdepth 1 -print -quit) ]]; then
        printf 'Shot output directory must be empty: %s\n' "$root" >&2
        exit 2
    fi
    printf '== %s\n' "$name"
    if ! timeout 960 xvfb-run -a -s '-screen 0 2000x1125x24' env \
        WGPU_BACKEND=vulkan VK_ICD_FILENAMES="${VK_ICD_FILENAMES:-/usr/share/vulkan/icd.d/lvp_icd.json}" \
        bash "$0" --run-private "$native" "$root" "$slots" "$script" > "$out/$name.log" 2>&1; then
        printf 'FAILED %s\n' "$name"
        grep -v '^$' "$out/$name.log" | tail -n 8 | cut -c1-300
        failed=1
    fi
done
exit "$failed"
