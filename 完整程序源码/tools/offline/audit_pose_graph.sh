#!/bin/bash
# From the repository root use WSL. Redirect stdout to a new CSV file.
set -euo pipefail
if (( $# < 1 )); then echo "usage: $0 results/<experiment>/<run>/native_dump [...]" >&2; exit 2; fi
rootfs="${IIRE_ROOTFS:-/var/tmp/iire-glim-rootfs-c94b84fe0eb2}"
src="$(cd "$(dirname "$0")" && pwd)"
dumps=()
for path in "$@"; do
  absolute=$(realpath "$path")
  [[ $absolute == "$PWD/results/"* && $absolute != *,* && -s "$absolute/graph.bin" ]] || exit 2
  dumps+=("/tmp/runs/${absolute#"$PWD/results/"}")
done
exec bwrap --unshare-all --ro-bind "$rootfs" / --dev /dev --proc /proc --tmpfs /tmp \
  --ro-bind "$src" /tmp/src --ro-bind "$PWD/results" /tmp/runs --chdir /tmp \
  --setenv LD_LIBRARY_PATH /root/ros2_ws/install/glim/lib:/usr/local/lib \
  bash -ec '
    g++ -std=c++17 -O1 -I/usr/include/eigen3 /tmp/src/audit_pose_graph.cpp /tmp/src/loop_support.cpp -o /tmp/check \
      -L/root/ros2_ws/install/glim/lib -Wl,--no-as-needed -lglim -lgtsam_points -lgtsam -lboost_serialization
    exec /tmp/check "$@"
  ' audit "${dumps[@]}"
