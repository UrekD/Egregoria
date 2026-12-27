#!/usr/bin/env bash
# Validate the actual ZIPs being packaged, including caller-supplied Windows slots.
set -euo pipefail

root=$1
shift
shopt -s nullglob dotglob
slots=("$@")
for path in "$root"/*; do
    if [[ ! -f $path || -L $path || $path == *.bc ]]; then
        printf 'Unexpected slot member: %s\n' "$path" >&2
        exit 1
    fi
    case $path in
        *.zip) id=${path##*/}; id=${id%.zip} ;;
        *.meta.json) id=${path##*/}; id=${id%.meta.json} ;;
        */lesce_town.build.json) id=lesce_town ;;
        *) continue ;;
    esac
    for known in "${slots[@]}"; do
        [[ $id != "$known" ]] || continue 2
    done
    slots+=("$id")
done
if (( ${#slots[@]} == 0 )); then
    echo 'No save slots to package' >&2
    exit 1
fi
for id in "${slots[@]}"; do
    for path in "$root/$id.zip" "$root/$id.meta.json"; do
        if [[ ! -s $path ]]; then
            printf 'Missing or empty slot file: %s\n' "$path" >&2
            exit 1
        fi
    done
    if [[ $id == lesce_town ]]; then
        cargo run --locked --release -p scenarios -- citymap-build --verify "$root"
    else
        cargo run --locked --release -p scenarios -- citymap-build --verify-slot "$root" "$id"
    fi
done
