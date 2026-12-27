#!/usr/bin/env bash
# Build the save slots for the v017_*.json shot scripts: v017_prep.sh OUT
# OUT must not exist yet. It gets the demo cities, the dry Lesce town, the water
# fixture and "old_city", a starter town that claims to come from 0.16.0.
# SCENARIOS overrides the scenarios binary.
set -euo pipefail

if [[ $# -ne 1 ]]; then
    sed -n '2,5s/^# *//p' "$0" >&2
    exit 2
fi
out=$(realpath -m -- "$1")
if [[ -e $out ]]; then
    printf 'Slot directory already exists: %s\n' "$out" >&2
    exit 2
fi
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
scenarios=$(realpath -- "${SCENARIOS:-${CARGO_TARGET_DIR:-target}/release/scenarios}")
mkdir -p -- "$out/build"
"$scenarios" demo-cities --save-root "$out/build/demo"
"$scenarios" water-fixtures --save-root "$out/build/water"
"$scenarios" citymap-build --out "$out/build/lesce" --input scripts/osm/release/lesce.json.gz \
    --sava-input scripts/osm/release/sava.json.gz --dry
find "$out/build" -type f \( -name 'starter_town*' -o -name 'showcase_city*' \
    -o -name 'water_acceptance*' -o -name 'lesce_town*' \) -exec cp -t "$out" -- {} +
python3 scripts/shots/v017_old_slot.py "$out" starter_town old_city 0.16.0
