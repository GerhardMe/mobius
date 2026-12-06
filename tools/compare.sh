#!/usr/bin/env bash
# compare.sh — check that a base commit's mobius-check and the working
# tree's agree, scene by scene, on the timeline.
#
#   tools/compare.sh [base] [flags...]
#
# base (default HEAD) is built in .cache/base-<short sha>/ (git archive,
# git init, git add -A, nix develop -c make; kept, so a second run is
# quick), the working tree with make in the repo root. Every scene in
# tools/data/scenes/*.json runs on both checks with the flags (e.g.
# --gpu); the runs' stdout is diffed after the noise is dropped (Surface:,
# the scene line, Physics on the GPU:, the frame time, GPU lines,
# Saved/Could not save). A run with fewer than 10 timeline lines (its
# "  t ..." half-second lines and its 4-space-indented body lines) is
# failed, so two crashed runs never compare equal. One line per scene
# (tools/data/scenes/<name>.json: same | differs | failed); the exit
# status is 0 iff every line says same.

set -u
set -o pipefail
shopt -s nullglob

# The repo root, and the working directory for the scenes and their runs.
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd) || exit 2
cd "$ROOT" || exit 2

# The base (default HEAD) and the flags passed on to mobius-check.
base="HEAD"
if [ "$#" -gt 0 ]; then
    base="$1"
    shift
fi
flags=("$@")

# The base's short sha, its build dir, and the two check binaries: the
# freshly built one in the repo root and the one in the base dir.
short=$(git rev-parse --short "$base") ||
    { echo "compare: cannot resolve base $base" >&2; exit 2; }
BASE_DIR="$ROOT/.cache/base-$short"
BASE_CHECK="$BASE_DIR/mobius-check"
WORK_CHECK="$ROOT/mobius-check"

# Build a tree with make in it (`nix develop -c make` when asked for, or
# when make is missing), the build's output to stderr so stdout stays one
# line per scene.
build_in() {
    local dir=$1 nix=$2
    local runner=()
    if [ "$nix" = yes ]; then
        command -v nix >/dev/null 2>&1 || { echo "compare: nix not found" >&2; return 1; }
        runner=(nix develop -c make)
    elif command -v make >/dev/null 2>&1; then
        runner=(make)
    else
        command -v nix >/dev/null 2>&1 ||
            { echo "compare: no make or nix" >&2; return 1; }
        runner=(nix develop -c make)
    fi
    (cd "$dir" && "${runner[@]}") >&2
}

# Build the base unless its dir already has the check (kept from a run
# before), and build the working tree.
if [ ! -x "$BASE_CHECK" ]; then
    mkdir -p "$BASE_DIR"
    git archive "$base" | tar -x -C "$BASE_DIR" ||
        { echo "compare: git archive failed" >&2; exit 2; }
    git -C "$BASE_DIR" init -q || exit 2
    git -C "$BASE_DIR" add -A || exit 2
    build_in "$BASE_DIR" yes || exit 2
fi
build_in "$ROOT" no || exit 2

# Both checks.
for check in "$BASE_CHECK" "$WORK_CHECK"; do
    [ -x "$check" ] || { echo "compare: no check binary at $check" >&2; exit 2; }
done

# The noise dropped when diffing a base run against a working-tree run:
# paths, device names, timings and the png path, not the motion.
FILTER_AWK='
/^Surface:/ { next }
/^Physics on the GPU:/ { next }
/^[^ ]+ on [^:]+: [0-9]+ bodies, [0-9]+ particles$/ { next }
/^  [0-9]+(\.[0-9]+)? ms a frame$/ { next }
/^  GPU/ { next }
/^(Saved|Could not save) / { next }
{ print }
'

# A run's timeline: its "  t ..." half-second lines and its 4-space-indented
# body lines. Fewer than 10 means the run failed.
timeline_count() {
    awk '/^  t / || /^    / { n++ } END { print n + 0 }' "$1"
}

# Run one scene on one check: mobius-check scene out.png [flags...].
run_one() {
    local check=$1 scene=$2 png=$3
    shift 3
    "$check" "$scene" "$png" "$@"
}

# The per-run stdout and png in a scratch dir under .cache (gitignored),
# cleaned at the start of each run so it holds only this run's files.
SCRATCH="$ROOT/.cache/compare"
rm -rf "$SCRATCH"
mkdir -p "$SCRATCH" || exit 2

overall=0
for scene in tools/data/scenes/*.json; do
    tag=${scene##*/}
    bstdout="$SCRATCH/$tag.base.out"
    wstdout="$SCRATCH/$tag.work.out"
    run_one "$BASE_CHECK" "$scene" "$SCRATCH/$tag.base.png" "${flags[@]}" \
        >"$bstdout" 2>"$SCRATCH/$tag.base.err"
    run_one "$WORK_CHECK" "$scene" "$SCRATCH/$tag.work.png" "${flags[@]}" \
        >"$wstdout" 2>"$SCRATCH/$tag.work.err"
    bcount=$(timeline_count "$bstdout")
    wcount=$(timeline_count "$wstdout")
    if [ "$bcount" -lt 10 ] || [ "$wcount" -lt 10 ]; then
        echo "$scene: failed"
        overall=1
        continue
    fi
    awk "$FILTER_AWK" "$bstdout" >"$SCRATCH/$tag.base.filt"
    awk "$FILTER_AWK" "$wstdout" >"$SCRATCH/$tag.work.filt"
    if cmp -s "$SCRATCH/$tag.base.filt" "$SCRATCH/$tag.work.filt"; then
        echo "$scene: same"
    else
        echo "$scene: differs"
        overall=1
    fi
done

exit "$overall"