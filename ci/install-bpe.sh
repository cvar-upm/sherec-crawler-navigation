#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
# SPDX-License-Identifier: BSD-3-Clause
set -eo pipefail

ros=${ROS_DISTRO:?ROS_DISTRO must be set}
[[ "$ros" == jazzy ]]
arch=$(dpkg --print-architecture)
case "$arch" in
    amd64|arm64) ;;
    *) echo "Unsupported architecture: $arch" >&2; exit 1 ;;
esac
base="https://cvar-upm.github.io/blockpluginengine/binary/$ros/latest"
archive="bpe-$ros-$arch.tar.gz"
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cd "$tmp"
curl --fail --silent --show-error --location --retry 3 -O "$base/$archive"
curl --fail --silent --show-error --location --retry 3 -O "$base/$archive.sha256"
sha256sum --check "$archive.sha256"
mkdir -p /opt/bpe
tar -xzf "$archive" -C /opt/bpe
manifest=/opt/bpe/BPE-BUILD-MANIFEST.txt
grep -Fx "ros=$ros" "$manifest"
grep -Fx "architecture=$arch" "$manifest"
grep -Fx 'build_type=Release' "$manifest"
grep -Ex 'commit=[0-9a-f]{40}' "$manifest"
grep -Fx 'VERSION_CODENAME=noble' "$manifest"
cat "$manifest"

source "/opt/ros/$ros/setup.bash"
rosdep update
rosdep install --from-paths /opt/bpe/share --ignore-src --rosdistro "$ros" \
    --skip-keys 'bpe_blackboard block_plugin_engine bpe_ros_boundary_plugins' \
    --dependency-types build --dependency-types buildtool \
    --dependency-types build_export --dependency-types buildtool_export \
    --dependency-types exec --as-root apt:false -y
# Test the full setup in a clean shell, as industrial_ci will use it.
env -i HOME="$HOME" PATH="$PATH" ROS_DISTRO="$ros" bash -eo pipefail <<'CHECK'
source /opt/bpe/setup.bash
for package in bpe_blackboard block_plugin_engine bpe_ros_boundary_plugins; do
    test "$(ros2 pkg prefix "$package")" = /opt/bpe
done
# Verify that the underlay also includes the base ROS installation.
test "$(ros2 pkg prefix rclcpp)" = "/opt/ros/$ROS_DISTRO"
CHECK
