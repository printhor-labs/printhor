#!/usr/bin/env bash
# Checks a deployed GitHub Pages site against the directory it was deployed from: every file, as a
# browser gets it (compressed: `Accept-Encoding: gzip`) and uncompressed, must have the contents of
# its copy in the directory (a directory URL, `dir/`, is checked as its `dir/index.html`).
#
# GitHub Pages once served files of a deploy empty, with a 200, for hours (2026-12-13): copies taken
# while the deploy was still writing them (an ETag of size 0), most of them compressed only. Browsers
# got an empty wasm, stylesheet and manifest; a plain request often got them whole. A new deploy
# mended it.
#
# The CDN may serve the former deploy for a while after a new one (it keeps a file 10 minutes,
# max-age=600), and the empty copies of a former deploy came back for a few minutes after the next
# one: the files that do not match yet are checked again, ATTEMPTS times (12 by default), WAIT seconds
# apart (60 by default).
#
# Usage: tools/pages-check.sh <site directory> <site URL>
#   e.g. tools/pages-check.sh site https://printhor-labs.github.io/printhor/
set -euo pipefail

site=${1:?usage: pages-check.sh <site directory> <site URL>}
base=${2:?usage: pages-check.sh <site directory> <site URL>}
base=${base%/}/
attempts=${ATTEMPTS:-12}
wait=${WAIT:-60}

sha256() {
  if command -v sha256sum > /dev/null; then sha256sum "$1" | cut -d' ' -f1; else shasum -a 256 "$1" | cut -d' ' -f1; fi
}

# The checks, "<encoding> <path>": the path relative to the site URL (empty: the site's root)
checks=()
while IFS= read -r file; do
  path=${file#./}
  for encoding in gzip identity; do
    checks+=("$encoding $path")
    case "$path" in
      index.html) checks+=("$encoding ") ;;
      */index.html) checks+=("$encoding ${path%index.html}") ;;
    esac
  done
done < <(cd "$site" && find . -type f ! -name '.*' | LC_ALL=C sort)
[ ${#checks[@]} -gt 0 ] || { echo "pages-check: no files in $site" >&2; exit 2; }

tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

# One check: the body (decoded) has the contents of the file. Prints what it got when it does not
check() {
  local encoding=$1 path=$2 file got
  file=$path
  case "$file" in "" | */) file=${file}index.html ;; esac
  rm -f "$tmp/body"
  got=$(curl -sS --compressed -H "Accept-Encoding: $encoding" -o "$tmp/body" -w '%{http_code} %{size_download}' \
    "$base$path" 2> /dev/null) || got="error 0"
  if [ "${got%% *}" = 200 ] && [ -f "$tmp/body" ] && [ "$(sha256 "$tmp/body")" = "$(sha256 "$site/$file")" ]; then
    return 0
  fi
  echo "  $base$path ($encoding): HTTP ${got%% *}, ${got#* } bytes received, not the $(wc -c < "$site/$file" | tr -d ' ') bytes deployed"
  return 1
}

pending=("${checks[@]}")
for attempt in $(seq 1 "$attempts"); do
  failed=()
  for item in "${pending[@]}"; do
    check "${item%% *}" "${item#* }" || failed+=("$item")
  done
  if [ ${#failed[@]} -eq 0 ]; then
    echo "pages-check: the ${#checks[@]} checks passed (attempt $attempt of $attempts)"
    exit 0
  fi
  echo "pages-check: attempt $attempt of $attempts, ${#failed[@]} of ${#checks[@]} checks failed"
  pending=("${failed[@]}")
  if [ "$attempt" -lt "$attempts" ]; then
    sleep "$wait"
  fi
done
echo "::error::pages-check: the site does not serve ${#pending[@]} files as deployed (above). Deploy again: re-run this workflow"
exit 1
