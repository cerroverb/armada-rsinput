#!/bin/bash
# record-repairs.sh: after a repair, saves each patch in repair-patches/ that differs from out/patches as
# repairs/<name>, with repairs/<name>.from holding the sha256 of the PR patch it replaces (out/pr-patches).
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p repairs
count=0
for p in repair-patches/*.patch; do
    name=$(basename "$p")
    [ -f "out/pr-patches/$name" ] || { echo "::error::The repair added a patch the PR branches do not have: $name"; exit 1; }
    cmp -s "$p" "out/patches/$name" && continue
    cp "$p" "repairs/$name"
    sha256sum "out/pr-patches/$name" | cut -d' ' -f1 > "repairs/$name.from"
    echo "repaired: $name"
    count=$((count + 1))
done
for p in out/patches/*.patch; do
    [ -f "repair-patches/$(basename "$p")" ] || { echo "::error::The repair removed $(basename "$p")"; exit 1; }
done
[ "$count" -gt 0 ] || { echo "::error::The build failed and the repair changed no patch"; exit 1; }
