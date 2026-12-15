#!/usr/bin/env bash
set -euo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
video='GoPro Hero 6.MP4'
url='https://archive.spacemit.com/spacemit-ai/model_zoo/eis/GoPro%20Hero%206.MP4'
sha256='7c73e5bff9677d929eb8ffa85de0e7f882050f03d0f71808d4cff12ea9f956c2'

verify() {
    printf '%s  %s\n' "$sha256" "$1" | sha256sum --check --status
}

if [[ -e "$video" ]]; then
    if verify "$video"; then
        echo "Already verified: $PWD/$video"
        exit 0
    fi
    echo "Checksum mismatch. Move the existing file aside and retry: $PWD/$video" >&2
    exit 1
fi

partial="$video.part"
exec 9< .
flock -n 9 || { echo "A download is already running in $PWD" >&2; exit 1; }
if [[ -e "$video" || -L "$video" || -L "$partial" ]]; then
    echo "Check the destination paths before retrying." >&2
    exit 1
fi

if [[ ! -f "$partial" ]] || ! verify "$partial"; then
    curl --fail --location --retry 3 --connect-timeout 15 \
        --speed-limit 1024 --speed-time 30 --continue-at - \
        --progress-bar --output "$partial" "$url"
    if ! verify "$partial"; then
        echo "SHA-256 mismatch. Move $partial aside and retry." >&2
        exit 1
    fi
fi

mv -- "$partial" "$video"
echo "Saved: $PWD/$video"
