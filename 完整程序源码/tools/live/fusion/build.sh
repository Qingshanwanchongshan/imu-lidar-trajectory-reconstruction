#!/bin/bash
set -euo pipefail
rootfs="$1"
out="$2"
src="$(cd "$(dirname "$0")" && pwd)"
mkdir -p "$out"
exec bwrap --unshare-all --ro-bind "$rootfs" / --dev /dev --proc /proc --tmpfs /tmp \
  --tmpfs /work --ro-bind "$src" /work/src --bind "$out" /tmp/out --chdir /work --setenv HOME /tmp \
  --setenv IIRE_LOOP_GATE "${5:-}" --setenv IIRE_CONTROLLED "${4:-0}" \
  --setenv IIRE_LOOP_POLICY "${3:-original}" --setenv LD_LIBRARY_PATH /usr/local/lib python3 -B /work/src/build.py
