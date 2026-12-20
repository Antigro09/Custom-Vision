#!/usr/bin/env bash
# Exercise the same pinned Pupil edits with compiler sanitizers, without a camera.
set -euo pipefail
cd "$(dirname "$0")/.."
root=$PWD
archive="${PUPIL_SOURCE_ARCHIVE:?Set PUPIL_SOURCE_ARCHIVE to the pinned Pupil 1.0.4.post11 source archive}"
mkdir -p build
work=$(mktemp -d build/pupil-sanity.XXXXXX)
trap 'rm -rf "$work"' EXIT
cp "$archive" "$work/pupil.tar.gz"
(
    cd "$work"
    hash=18980da3d3a341e94401cac341768dd453c992d9f0e19a9e6dfdd5c326ff46c4
    echo "$hash  pupil.tar.gz" | shasum -a 256 -c -
    tar -xzf pupil.tar.gz --strip-components=1
    python3 "$root/scripts/optimize_pupil.py" apriltags-source
    cd apriltags-source
    for kind in address,undefined thread; do
        "${CC:-clang}" -O2 -g -fsanitize="$kind" -fno-omit-frame-pointer -I. -pthread -o ../sanity \
            "$root/tests/pupil_sanity.c" apriltag.c apriltag_quad_thresh.c tag36h11.c common/*.c -lm
        UBSAN_OPTIONS=halt_on_error=1 TSAN_OPTIONS=halt_on_error=1 ../sanity
    done
)
