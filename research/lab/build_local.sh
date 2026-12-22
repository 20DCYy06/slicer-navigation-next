#!/bin/bash
# Build an isolated ROS1 local controller against the recorded install.
set -euo pipefail
lab=${1:?lab data directory}
variant=${2:?isolated controller variant}
root=$(cd "$(dirname "$0")/../.." && pwd -P)
src=$root/src/slicer_navigation/plugins
release=$lab/b-base/release/install
dir=$lab/offline
mkdir -p "$dir"
case "$variant" in
  rebuilt) steps=() ;;
  pivot) steps=(pivot) ;;
  aim) steps=(pivot aim) ;;
  signed) steps=(pivot aim signed) ;;
  owned) steps=(pivot aim signed owned) ;;
  *) exit 2 ;;
esac
plugin=$dir/$variant.cpp
dest=$dir/$variant.so
test ! -e "$dest"
test "$(sha256sum "$src/native_teb_planner.cpp" | cut -d' ' -f1)" = a0a91cdad17e26081dbbe351453dfb2f27aa1414c90253856ab2219c02adfc7f
cp "$src/native_teb_planner.cpp" "$plugin.partial"
for step in "${steps[@]}"; do
  patch --batch --fuzz=0 "$plugin.partial" "$root/research/lab/candidates/$step.patch"
done
mv "$plugin.partial" "$plugin"
g++ -std=c++14 -O2 -DNDEBUG -fPIC -shared -Wl,--no-undefined \
  -I"$src/include" -I"$release/include" "$plugin" -o "$dest.partial" \
  $(pkg-config --cflags --libs base_local_planner costmap_2d nav_core tf2_geometry_msgs pluginlib roscpp)
mv "$dest.partial" "$dest"
sha256sum "$plugin" "$dest"
