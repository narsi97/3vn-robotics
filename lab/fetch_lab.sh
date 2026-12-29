#!/usr/bin/env bash
# Fetch three.js, the one library the browser lab is drawn with, into
# vendor/three/, which is gitignored like the rest of vendor/.
#
# three.js is MIT. It is NOT vendored into git for the same reason the
# SO-101's meshes are not: this repository carries its own code and
# fetches everybody else's, pinned, so the upstream copy stays the
# authoritative one and a local edit cannot hide in it.
#
# And it is not loaded from a CDN at run time, because the site's CSP is
# `script-src 'self'`: a script from anywhere but the site itself is
# blocked. So it is fetched here, at build time, and served beside the
# pages like nav.js and theme.js.
set -euo pipefail

# PINNED to one release, and every file is checksummed. A third-party
# library is a dependency, and a dependency gets a version: the same
# rule as scripts/fetch_so101.sh.
#
# To take a newer release: run with THREE_VERSION=<new> THREE_TOFU=1,
# which fetches every file again and prints its checksum. Read the release
# notes for anything the lab uses (OrbitControls, the renderer, the
# geometry and material classes), run `make site` and drive the lab, and
# only then set VERSION's default and paste the new checksums below.
# Editing this file is what makes `make site` run it again (the
# Makefile's vendor targets depend on it).
#
# r170 is the last release whose three.module.min.js is one file. From
# r171 it imports a second, three.core.min.js, which is one more file
# to pin, not a reason to stay.
VERSION="${THREE_VERSION:-0.170.0}"
BASE="https://cdn.jsdelivr.net/npm/three@$VERSION"
HERE="$(cd "$(dirname "$0")/.." && pwd)"
OUT="$HERE/vendor/three"

# path in the package -> sha256 of that file at $VERSION. LICENSE is the
# MIT permission notice, which has to be served with the code: neither
# JavaScript file carries it in full.
FILES="
build/three.module.min.js 08fd7545d13d2c7fb65ab691530a802dafefd638596501854f267d0fb13c39e7
examples/jsm/controls/OrbitControls.js 80efaadea4f8a636a65fb0bd08bfef62f3d93a0bb94e2e7500f23176c5c07f4e
LICENSE 4c40a1ef62450b857c3b2aaf294936304cd552d965fbcd9d32d4c5bcf4ba4454
"

sha256() {
  if command -v sha256sum >/dev/null 2>&1; then
    sha256sum "$1" | cut -d' ' -f1
  else
    shasum -a 256 "$1" | cut -d' ' -f1
  fi
}

# One file, asked for again if it is refused: the same function as in
# scripts/fetch_so101.sh, which says why. lab/test_fetch.py holds the two
# together.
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

mkdir -p "$OUT"
# Which release the files here came from. A file is only skipped if it is
# both the pinned bytes AND from this VERSION; with THREE_TOFU=1 nothing is
# skipped, because the point of that run is to see the new checksums.
have="$(cat "$OUT/VERSION" 2>/dev/null || true)"
failed=0
while read -r path want; do
  [ -n "$path" ] || continue
  name="$(basename "$path")"
  # Already here, this release, the pinned bytes: no network needed.
  if [ "${THREE_TOFU:-0}" != 1 ] && [ "$have" = "$VERSION" ] \
     && [ -f "$OUT/$name" ] && [ "$(sha256 "$OUT/$name")" = "$want" ]; then
    continue
  fi
  echo "  fetching three@$VERSION/$path"
  fetch "$BASE/$path" "$OUT/$name.part"
  got="$(sha256 "$OUT/$name.part")"
  if [ "${THREE_TOFU:-0}" = 1 ]; then
    echo "    $path $got"
    mv "$OUT/$name.part" "$OUT/$name"
  elif [ "$got" != "$want" ]; then
    rm -f "$OUT/$name.part"
    echo "  $name does not match its pinned checksum." >&2
    echo "    expected $want" >&2
    echo "    got      $got" >&2
    failed=1
  else
    mv "$OUT/$name.part" "$OUT/$name"
  fi
done <<< "$FILES"

if [ "$failed" = 1 ]; then
  echo "  Nothing mismatched was installed. If VERSION was changed on" >&2
  echo "  purpose, run with THREE_TOFU=1 and update the checksums in $0." >&2
  exit 1
fi
echo "$VERSION" > "$OUT/VERSION"

cat > "$OUT/NOTICE" <<NOTICE
three.js $VERSION
Copyright 2010-2024 Three.js Authors
Licensed under the MIT License: the full text is in LICENSE, beside this file.
Source: https://github.com/mrdoob/three.js (npm: three@$VERSION)

Fetched unmodified by lab/fetch_lab.sh. The site build rewrites the
addon's bare \`from 'three'\` import to a relative path, because an
import map would be an inline script and the site's CSP refuses those.
NOTICE
