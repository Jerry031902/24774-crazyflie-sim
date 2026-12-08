#!/usr/bin/env bash
# Run from the extracted submission root. Copies only the supplied config seed.
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$root"
mkdir -p build/include/generated
if [[ ! -f build/include/generated/autoconf.h ]]; then
  cp submission_support/autoconf_47_17.h build/include/generated/autoconf.h
elif ! cmp -s submission_support/autoconf_47_17.h build/include/generated/autoconf.h; then
  echo 'Existing build configuration differs; refusing to overwrite it.' >&2
  exit 1
fi
if command -v ffmpeg >/dev/null 2>&1; then
  mkdir -p build/video_tools
  if [[ ! -e build/video_tools/ffmpeg ]]; then ln -s "$(command -v ffmpeg)" build/video_tools/ffmpeg; fi
fi
echo 'Configuration seed ready. Install Python dependencies in .venv; see README_SUBMISSION_EN.md.'
