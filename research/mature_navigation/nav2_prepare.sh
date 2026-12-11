#!/bin/bash
# Stage an isolated ARM64 Nav2 runtime. Set NAV2_DEBS to reuse the verified cache.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
staging=${1:?Usage: nav2_prepare.sh STAGING_DIRECTORY}
mkdir -p "$staging"
staging=$(cd "$staging" && pwd)
digest=sha256:5fbf79aad233a97591c80c58d70681888db348ef282b4c107ba98eaf0f875099
oci=${NAV2_OCI:-$staging/nav2-oci}
debs=${NAV2_DEBS:-$staging/nav2-debs}
fs=$staging/nav2-bundle/rootfs
if [[ ! -d "$oci/blobs" ]]; then
    skopeo copy --preserve-digests "docker://ghcr.io/ros-navigation/nav2_docker@$digest" "oci:$oci:nav2"
fi
python3 - "$oci/index.json" "$digest" <<'PY'
import json, sys
entries = json.load(open(sys.argv[1]))["manifests"]
if not any(m["digest"] == sys.argv[2] and m.get("annotations", {}).get("org.opencontainers.image.ref.name") == "nav2" for m in entries):
    sys.exit("unexpected OCI manifest for nav2")
PY
if [[ ! -d "$fs" ]]; then
    umoci unpack --rootless --image "$oci:nav2" "$staging/nav2-bundle"
fi
mkdir -p "$debs" "$fs/study" "$fs/run-data"
while read -r name version digest url; do
    file=$debs/$name.deb
    if [[ ! -f "$file" ]]; then
        curl --fail --location --retry 2 "$url" -o "$file.part"
        mv "$file.part" "$file"
    fi
    printf '%s  %s\n' "$digest" "$file" | sha256sum -c --quiet
    env -i PATH=/usr/sbin:/usr/bin:/sbin:/bin bwrap --unshare-all --die-with-parent --bind "$fs" / \
        --dev /dev --proc /proc --tmpfs /tmp --ro-bind "$debs" /run-data \
        /usr/bin/dpkg-deb -x "/run-data/$name.deb" /
done < "$here/nav2_debs.tsv"
# The GHCR image's MPPI libraries use SVE, absent on Orin. Same-release ROS buildfarm binaries.
for plugin in libmppi_controller.so libmppi_critics.so; do
    install -m 755 "$fs/opt/ros/jazzy/lib/$plugin" "$fs/root/nav2_ws/install/nav2_mppi_controller/lib/$plugin"
done
export NAV2_ROOTFS="$fs"
mkdir -p "$here/build/nav2_worker"
"$here/nav2_in_image.sh" "$here/build/nav2_worker" cmake -S /study/nav2_worker -B /run-data -DCMAKE_BUILD_TYPE=Release
"$here/nav2_in_image.sh" "$here/build/nav2_worker" cmake --build /run-data -j2
