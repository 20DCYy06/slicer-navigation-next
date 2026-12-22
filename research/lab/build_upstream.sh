#!/bin/bash
# Build a private noetic-devel library and a replay linked to that exact ABI.
# Put the codeload tarball in the supplied directory first. No system install.
set -eo pipefail
lab=$(cd "$(dirname "$0")" && pwd -P)
up=$(cd "${1:?private build directory}" && pwd -P)
cd "$up"
sha=6550639867fdc4a76444dea4a2c664cf475d0925
echo "de8cd6cada24feddac5054be214d24a57192f920f4daad0649b378ab673d30d2  $sha.tar.gz" | sha256sum -c -
src=$up/src
if [[ ! -d $src ]]; then
  mkdir "$src"
  tar -xzf "$sha.tar.gz" --strip-components=1 -C "$src" --no-same-owner
fi
test "$(git hash-object "$src/src/optimal_planner.cpp")" = bad65f8ebb80d789f3db3d7370f1b71d7d5d9902
test "$(git hash-object "$src/src/teb_local_planner_ros.cpp")" = 7b94fec03256941c7c3dc0895747f35e7506f4cc
source /opt/ros/noetic/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:1 ROS_HOME="$up/ros" CATKIN_SHELL=bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
cmake -S "$src" -B "$up/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS_RELEASE="-O2 -DNDEBUG" \
  -DCMAKE_INSTALL_PREFIX="$up/install" -DPYTHON_EXECUTABLE=/usr/bin/python3 -DCATKIN_ENABLE_TESTING=OFF
cmake --build "$up/build" --target teb_local_planner -- -j1
lib=$up/build/devel/lib
export PKG_CONFIG_PATH=$lib/pkgconfig:$PKG_CONFIG_PATH
export LD_LIBRARY_PATH=$lib:$LD_LIBRARY_PATH
test "$(pkg-config --variable=prefix teb_local_planner)" = "$up/build/devel"
g++ -std=c++14 -DTEB_6550639 -O1 -DNDEBUG -Wno-deprecated-declarations "$lab/replay.cpp" \
  -Wl,-rpath,"$lib" -o "$up/checker.partial" $(pkg-config --cflags --libs teb_local_planner costmap_2d base_local_planner) -lz
ldd "$up/checker.partial" | grep -F "libteb_local_planner.so => $lib/libteb_local_planner.so "
mv "$up/checker.partial" "$up/checker"
sha256sum checker "$lib/libteb_local_planner.so"
