#!/bin/bash
set -euo pipefail
output_dir="$1"
bag_dir="$2"
rootfs="$3"
test -f "$rootfs/ros_entrypoint.sh"
test -d "$rootfs/work"
args=(--unshare-all --share-net --ro-bind "$rootfs" / --dev /dev --proc /proc --tmpfs /tmp
      --bind "$output_dir" /work --ro-bind "$output_dir/code" /work/code
      --ro-bind "$output_dir/config" /work/config --chdir /work
      --setenv HOME /tmp --setenv LD_LIBRARY_PATH /usr/local/lib
      --setenv ROS_DISTRO humble --setenv ROS_LOCALHOST_ONLY 1 --setenv ROS_DOMAIN_ID 61
      --setenv ROS_LOG_DIR /work/ros_logs --setenv PYTHONDONTWRITEBYTECODE 1)
if test "$#" -ge 6; then
  args+=(--ro-bind "$output_dir/code/libglim.so" /root/ros2_ws/install/glim/lib/libglim.so
         --setenv IIRE_MODULES "$4" --setenv IIRE_SEED "$5" --setenv IIRE_A_MODE "$6")
fi
if test "$#" -eq 7; then
  args+=(--setenv IIRE_LOOP_GATE "$7")
fi
if test "$bag_dir" != '-'; then
  args+=(--ro-bind "$bag_dir" /work/bag)
fi
exec bwrap "${args[@]}" /ros_entrypoint.sh python3 -B /work/code/ros_runtime.py
