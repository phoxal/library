#!/bin/sh
set -eu

if git ls-files --stage | awk '$1 != 100644 && $1 != 100755 { invalid = 1 } END { exit !invalid }'; then
    printf '%s\n' 'A Library snapshot can contain only ordinary files.' >&2
    exit 1
fi

find . -name '*.xml' -type f -exec xmllint --nonet --noout {} +

(
    cd components/robots/ur5e/assets
    checksums=$(jq -er '.meshes[] | "\(.glb_sha256)  \(.link).glb"' provenance.json)
    printf '%s\n' "$checksums" | shasum -a 256 -c -
)
(
    cd components/computing-and-communications/esp32-devkitc-v4/assets
    shasum -a 256 -c SHA256SUMS
)
