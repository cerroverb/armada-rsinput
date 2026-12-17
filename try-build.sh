#!/bin/bash
# try-build.sh: the repair step's build. Builds the newest Armada commit (out/newest-commit) with the patches in
# repair-patches/, keeps that commit's kernel tree with only Armada's patches in work/tree (a git repository),
# writes the whole output to .build-error.log and prints its end.
set -uo pipefail
cd "$(dirname "$0")"
commit=$(cat out/newest-commit)
if KEEP_SRC=$PWD/work/tree ./build-module.sh armada "$commit" repair-patches work/repair.ko > .build-error.log 2>&1; then
    tail -3 .build-error.log
    echo "BUILD OK"
else
    tail -40 .build-error.log
    echo "BUILD FAILED"
    exit 1
fi
