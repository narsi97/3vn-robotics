#!/usr/bin/env bash
# Fetch the upstream SO-101 description into vendor/, which is gitignored.
#
# The arm is TheRobotStudio's SO-ARM100/SO-101, Apache-2.0. Apache-2.0
# permits commercial use, which is the whole reason this is usable here
# and EEZYbotARM was not: that one is CC BY-NC, and a NonCommercial
# licence and a paid course do not mix.
#
# NOT vendored into git. The STLs are binary blobs and this repository
# does not carry those -- a design rule from Phase 0, and the reason the
# 3VN arm is built from primitives. Fetching keeps the rule and keeps
# the upstream copy authoritative rather than forked by accident.
set -euo pipefail

# PINNED to one upstream commit, and the URDF is checksummed.
#
# This used to fetch from `main`. That made every build depend on
# whatever upstream had pushed that morning: a renamed joint there would
# have failed our tests here with nothing changed in this repository,
# and a moved limit would have changed what the simulated arm does with
# nobody deciding it should. A third-party description is a dependency,
# and a dependency gets a version.
#
# To take a newer upstream: set REF to the new commit, run this, read
# the diff of vendor/so101/so101.urdf, run `make test-ros
# PROFILE=so101_follower`, and only then update URDF_SHA256.
REF="${SO101_REF:-5f6d2b876a53a4872e405b991dd925556c9e38a4}"
URDF_SHA256="${SO101_URDF_SHA256:-3a65d2d35e68a8d2f0c2cc176d19b884506543c93ba72980145b80abe276022c}"

REPO="https://raw.githubusercontent.com/TheRobotStudio/SO-ARM100/$REF"
SIM=Simulation/SO101
HERE="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$HERE/vendor/so101"

sha256() {
  if command -v sha256sum >/dev/null 2>&1; then
    sha256sum "$1" | cut -d' ' -f1
  else
    shasum -a 256 "$1" | cut -d' ' -f1
  fi
}

# One file, asked for again if it is refused. GitHub's file server turns
# one request away now and then (503) while it answers the ones beside it,
# and so does jsDelivr (403): 9 of 3990 from 2026-12-22 to 29, and every
# one failed the run it was in. So: five tries, 2, 4, 8 and 16 seconds
# apart, and a server that goes quiet (20 s to connect, 30 s without a
# byte) counts as refusing. A wrong address (404) will not come right, so
# it ends at once. curl's own --retry would leave a 403 alone, and with
# --retry-all-errors it would wait for a 404 as well.
#
# --proto =https: a redirect may never downgrade to plain HTTP. The URDF
# is checksummed, but the meshes are trusted on the pinned commit alone,
# so the transport is the only thing vouching for them.
#
# lab/fetch_lab.sh has the same function, since the site's image takes each
# script by itself. lab/test_fetch.py holds the two together, and shows
# them a server that refuses.
fetch() {  # fetch URL FILE
  local url="$1" file="$2" try=1 pause=2 code
  until code="$(curl -fsSL --proto =https --tlsv1.2 --connect-timeout 20 \
                     --speed-time 30 -w '%{http_code}' "$url" -o "$file")"; do
    case "$code" in
      403 | 408 | 429) ;;                # not now
      4??) echo "  no such file, so not asked for again: $url" >&2; return 1 ;;
    esac
    if [ "$try" = 5 ]; then
      echo "  gave up after $try tries: $url" >&2
      return 1
    fi
    echo "    asking again in $pause s" >&2
    sleep "$pause"
    try=$((try + 1)) pause=$((pause * 2))
  done
}

# Optional parts the real arm is fitted with and the URDF does not name
# (the profile's `fitted:` block): the wrist camera mount, which replaces
# the gripper's body. Each is checksummed, as the URDF is. Fetched first,
# and alone with `--optional`: a checkout that has the arm already needs
# only these.
OPTIONAL=(
  "Optional/Wrist_Cam_Mount_32x32_UVC_Module/stl/Wrist_Cam_Mount_32x32_UVC_Module_SO101.stl b4345ccf23f1f2ed3f4885c205cac5afbed6ddd1b183617c4801751e3bafb7b4"
)
mkdir -p "$OUT/optional"
for entry in "${OPTIONAL[@]}"; do
  path="${entry% *}"; want="${entry##* }"
  dest="$OUT/optional/$(basename "$path")"
  if [ -f "$dest" ] && [ "$(sha256 "$dest")" = "$want" ]; then continue; fi
  echo "  fetching $path"
  fetch "$REPO/$path" "$dest.part"
  if [ "$(sha256 "$dest.part")" != "$want" ]; then
    rm -f "$dest.part"
    echo "  $path does not match its pinned checksum; nothing installed." >&2
    exit 1
  fi
  mv "$dest.part" "$dest"
done
if [ "${1:-}" = "--optional" ]; then echo "  ok -> $OUT/optional"; exit 0; fi

mkdir -p "$OUT/assets"
echo "  fetching $SIM/so101_new_calib.urdf @ ${REF:0:12}"
fetch "$REPO/$SIM/so101_new_calib.urdf" "$OUT/so101.urdf.part"

GOT="$(sha256 "$OUT/so101.urdf.part")"
if [ "$GOT" != "$URDF_SHA256" ]; then
  rm -f "$OUT/so101.urdf.part"
  echo "" >&2
  echo "  so101.urdf does not match its pinned checksum." >&2
  echo "    expected $URDF_SHA256" >&2
  echo "    got      $GOT" >&2
  echo "  Nothing was installed. If REF was changed on purpose, review" >&2
  echo "  the new file and update URDF_SHA256 in $0." >&2
  exit 1
fi

# Pull exactly the meshes this URDF names, rather than guessing a list
# that upstream can change underneath us.
grep -o 'filename="assets/[^"]*"' "$OUT/so101.urdf.part" \
  | sed 's/filename="assets\///;s/"$//' | sort -u | while read -r mesh; do
    echo "  fetching assets/$mesh"
    fetch "$REPO/$SIM/assets/$mesh" "$OUT/assets/$mesh"
done

# The URDF goes into place LAST. The Makefile takes vendor/so101/so101.urdf
# as the sign that the arm has been fetched, so it must not appear before
# every mesh it names has: a run cut off half-way through the meshes then
# leaves no URDF, and the next `make site` fetches again instead of
# building from a partial set.
mv "$OUT/so101.urdf.part" "$OUT/so101.urdf"

cat > "$OUT/NOTICE" <<NOTICE
SO-ARM100 / SO-101 robot description and meshes
Copyright TheRobotStudio and contributors
Licensed under the Apache License, Version 2.0
Source: https://github.com/TheRobotStudio/SO-ARM100
Commit: $REF
so101.urdf sha256: $URDF_SHA256

Fetched unmodified by scripts/fetch_so101.sh. 3VN adds a world anchor,
ros2_control and Gazebo tags, servo-derived limits and named poses in a
separate overlay, built in memory at launch from
src/threevn_robot_description/config/so101_follower.yaml, and does not
modify these files.
NOTICE

echo "  $(ls "$OUT/assets" | wc -l | tr -d ' ') meshes in $OUT/assets"
echo "  ok -> $OUT"
