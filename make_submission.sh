#!/bin/sh
# Build the Phase 1 submission archive (rulebook 4.5): <TeamName>_Submission.zip containing the full
# PeraBots_UC project folder, without caches or per-user Webots files.
# Usage: ./make_submission.sh TeamName
set -e
[ -n "$1" ] || { echo "usage: $0 TeamName"; exit 1; }
cd "$(dirname "$0")"
out="$1_Submission.zip"
find PeraBots_UC -name __pycache__ -type d -prune -exec rm -rf {} +
rm -f "$out"
zip -r "$out" PeraBots_UC -x '*/__pycache__/*' '*.pyc' 'PeraBots_UC/worlds/.*'
unzip -l "$out"
