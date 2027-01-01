#!/usr/bin/env bash
# Writes the ZIP of a declared version, for example: tools/release.sh v1
# It only writes a file on this computer. Publishing it is a separate decision.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")/.."
version="$1"
[ -n "$version" ] && [ -f "challenges/01-robot-sumo/standard/$version.json" ] || { echo "There is no declared standard '$version'."; exit 1; }
[ -z "$(git status --porcelain)" ] || { echo "Commit or undo your changes first."; exit 1; }
./play standard check
git archive --format=zip --prefix="robo-rumble-$version/" -o "robo-rumble-$version.zip" HEAD
echo "wrote robo-rumble-$version.zip"
