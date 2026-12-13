#!/bin/bash
# Publishes the newest successful Mac and Windows builds on the download page
# https://jackysheitan.tailbe95bb.ts.net/hub/jkshfx/ (files in ~/projects/hub/site/jkshfx).
# Does nothing for a platform whose newest build is already published.
set -euo pipefail
GH="$HOME/bin/gh"; REPO=julienjcqmn-afk/jkshfx
OUT="$HOME/projects/hub/site/jkshfx"

# publish <workflow file> <artifact name> <archive file> <file that must be inside> <version file> <run file>
publish() {
  local wf=$1 art=$2 file=$3 inside=$4 vfile=$5 rfile=$6 RUN NUM
  read -r RUN NUM < <("$GH" run list -R "$REPO" -w "$wf" -s success -L 1 --json databaseId,number -q '.[0] | "\(.databaseId) \(.number)"')
  [ -n "${RUN:-}" ] && [ "$RUN" != null ] || return 0  # no successful build yet
  [ "$(cat "$OUT/$rfile" 2>/dev/null)" = "$RUN" ] && return 0
  local TMP; TMP=$(mktemp -d)
  "$GH" run download "$RUN" -R "$REPO" -n "$art" -D "$TMP"
  local A="$TMP/$file"
  [ -f "$A" ] || { echo "$art build has no $file" >&2; rm -rf "$TMP"; return 1; }
  case "$file" in
    *.tar.gz) tar -tzf "$A" | grep -x "$inside" > /dev/null ;;  # not grep -q: it stops early and tar then fails under pipefail
    *.zip) python3 -c "import sys,zipfile; sys.exit(0 if sys.argv[2] in zipfile.ZipFile(sys.argv[1]).namelist() else 1)" "$A" "$inside" ;;
  esac || { echo "$file looks wrong" >&2; rm -rf "$TMP"; return 1; }
  local VERSION; VERSION=$(cat "$TMP/version.txt" 2>/dev/null || echo "0.1.$NUM")
  [[ "$VERSION" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || VERSION="0.1.$NUM"
  cp "$A" "$OUT/$file.new"
  (cd "$OUT" && sha256sum "$file.new" | sed 's/\.new$//' > "$file.sha256.new")
  mv "$OUT/$file.new" "$OUT/$file"
  mv "$OUT/$file.sha256.new" "$OUT/$file.sha256"
  for t in "$TMP"/INSTALL*.txt; do [ -f "$t" ] && cp "$t" "$OUT/"; done
  echo "$VERSION" > "$OUT/$vfile"
  echo "$RUN" > "$OUT/$rfile"
  [ "$vfile" = version.txt ] && date -u +%Y-%m-%d > "$OUT/date.txt"
  chmod a+r "$OUT"/*
  rm -rf "$TMP"
  echo "published JKSH FX $VERSION ($art)"
}

FAIL=0
publish build-mac.yml JkshFX-mac JKSH-FX-mac.tar.gz "JKSH EQ.component/Contents/MacOS/JKSH EQ" version.txt run-mac.txt || FAIL=1
# Windows paused (user, 2026-12-13: "we all use Mac"; workflow disabled on GitHub). Re-enable both when asked.
# publish build-windows.yml JkshFX-windows JKSH-FX-windows.zip "JKSH EQ.vst3/Contents/x86_64-win/JKSH EQ.vst3" version-windows.txt run-windows.txt || FAIL=1
exit $FAIL
