#!/usr/bin/env bash
set -euo pipefail

# collect_experiment_hashes.sh
# Collect the latest commit short-hash and branch for the single
# repository of interest: ~/code_bases/projection-tuv
# Writes a timestamped file under system_id/experiment_hashes.
#
# Usage:
#   ./collect_experiment_hashes.sh [--dry-run]

BASE_DIR="/home/risc/code_bases/system_id"
OUT_DIR="$BASE_DIR/experiment_hashes"
TIMESTAMP=$(date +%Y%m%d_%H%M%S)
OUT_FILE="$OUT_DIR/${TIMESTAMP}_hashes.txt"

DRY_RUN=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --dry-run) DRY_RUN=1; shift ;;
    -h|--help)
      cat <<'USAGE'
Usage: collect_experiment_hashes.sh [--dry-run]

Collect the latest short commit hash and branch for the single repository
of interest: $HOME/code_bases/projection-tuv. The output is written to
system_id/experiment_hashes/<timestamp>_hashes.txt
USAGE
      exit 0 ;;
    *) echo "Unknown arg: $1"; exit 2 ;;
  esac
done

PROJ_REPO="$HOME/code_bases/projection-tuv"

if [[ ! -d "$PROJ_REPO" ]]; then
  echo "Error: $PROJ_REPO not found; cannot collect hashes." >&2
  exit 1
fi

if [[ ! -d "$PROJ_REPO/.git" ]]; then
  echo "Error: $PROJ_REPO does not appear to be a git repository (no .git)." >&2
  exit 1
fi

if [[ $DRY_RUN -eq 1 ]]; then
  echo "DRY RUN: would write to: $OUT_FILE"
  echo "Repository: $PROJ_REPO"
  echo "  Latest HEAD:"
  git -C "$PROJ_REPO" rev-parse --short HEAD 2>/dev/null || echo "    (no HEAD)"
  echo "  Commit count: $(git -C "$PROJ_REPO" rev-list --count HEAD 2>/dev/null || echo 0)"
  exit 0
fi

mkdir -p "$OUT_DIR"

echo "Experiment hashes collected on: $(date -u)" > "$OUT_FILE"
echo "Repository: $PROJ_REPO" >> "$OUT_FILE"
echo "" >> "$OUT_FILE"

name=$(basename "$PROJ_REPO")
echo "== Repository: $name ==" >> "$OUT_FILE"
branch=$(git -C "$PROJ_REPO" rev-parse --abbrev-ref HEAD 2>/dev/null || true)
if [[ -n "$branch" && "$branch" != "HEAD" ]]; then
  echo "Branch: $branch" >> "$OUT_FILE"
fi
short_hash=$(git -C "$PROJ_REPO" rev-parse --short HEAD 2>/dev/null || true)
if [[ -z "$short_hash" ]]; then
  echo "Latest: (no HEAD or error)" >> "$OUT_FILE"
else
  echo "Latest: $short_hash" >> "$OUT_FILE"
fi
echo "" >> "$OUT_FILE"

echo "Wrote latest commit hash for repository '$name' to: $OUT_FILE"

exit 0
