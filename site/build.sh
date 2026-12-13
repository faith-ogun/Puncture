#!/usr/bin/env bash
# Assembles Puncture's public website in site/public/ (git-ignored) for Firebase Hosting:
#   /            site/index.html, its images (site/img/) and the logo, mark and hero GIF (assets/)
#   /simulator/  sim/preview/: the browser-only rig simulator with its JavaScript stand-in for the guard
#   /codelab/    site/codelab/: the codelab companion
# firebase.json runs this before every deploy:  firebase deploy --only hosting --project puncture-qnx
# It then checks that site/public/ holds only the site's own pages, images and fonts.
set -euo pipefail

root="$(cd "$(dirname "$0")/.." && pwd)"
out="$root/site/public"

rm -rf "$out"
mkdir -p "$out/assets" "$out/img" "$out/simulator" "$out/codelab"

cp "$root/site/index.html" "$root/site/404.html" "$out/"
cp "$root"/site/img/*.webp "$root"/site/img/*.jpg "$out/img/"
cp "$root/assets/puncture-logo.png" "$root/assets/puncture-logo-dark.png" "$root/assets/puncture-mark.png" "$out/assets/"
cp "$root/assets/readme/hero.gif" "$out/assets/hero.gif"
cp "$root/sim/preview/index.html" "$root/sim/preview/puncture-logo.png" "$root/sim/preview/puncture-mark.png" "$out/simulator/"
cp -R "$root/site/codelab/." "$out/codelab/"
find "$out" -name '.DS_Store' -delete

# Only the site's own files: pages, images and fonts.
bad="$(find "$out" -type f ! \( -name '*.html' -o -name '*.png' -o -name '*.webp' -o -name '*.jpg' -o -name '*.gif' -o -name '*.mp4' \
  -o -name '*.svg' -o -name '*.ico' -o -name '*.woff2' -o -name '*.css' -o -name '*.js' \) -print)"
if [ -n "$bad" ]; then
  echo "build.sh: files that do not belong on the site:" >&2
  echo "$bad" >&2
  exit 1
fi
# No QNX files, no notes from the private notebook, no local paths.
if find "$out" -type f \( -name '*.ifs' -o -name '*.img' -o -name '*.qcow2' -o -iname 'qnxlicense*' -o -name '*.md' \
     -o -iname 'CLAUDE*' -o -name '.env*' \) -print | grep -q .; then
  echo "build.sh: a QNX image, licence, note or key file is in site/public/" >&2
  exit 1
fi
if grep -rIlE '/Users/|file://|vault/|\.claude' "$out" >/dev/null; then
  echo "build.sh: a local path or private reference in:" >&2
  grep -rIlE '/Users/|file://|vault/|\.claude' "$out" >&2
  exit 1
fi

count="$(find "$out" -type f | wc -l | tr -d ' ')"
size="$(du -sh "$out" | cut -f1)"
echo "build.sh: site/public/ ready: $count files, $size"
