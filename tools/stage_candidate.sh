#!/usr/bin/env bash
set -eo pipefail

root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)
cd "$root"
if [[ -n $(git status --porcelain) ]]; then
    printf '%s\n' 'Commit or isolate source changes before staging a field candidate.' >&2
    exit 2
fi
for package in slicer_interfaces slicer_base slicer_localization slicer_perception slicer_navigation slicer_gnss slicer_bringup slicer_operator_ui; do
    test -f "install/share/$package/package.xml" || {
        printf 'Build a complete install first. Missing %s\n' "$package" >&2
        exit 2
    }
done
test -f install/share/slicer_base/c30d/rtk/c30d_link.py
test -x install/lib/slicer_operator_ui/operator_ui.py
test -x install/lib/fast_lio/fastlio_mapping
test -x install/lib/livox_ros_driver2/livox_ros_driver2_node
revision=$(git rev-parse HEAD)
if [[ ! -f install/.slicer-candidate-revision || $(<install/.slicer-candidate-revision) != "$revision" ]]; then
    printf '%s\n' 'Build the selected commit before staging it.' >&2
    exit 2
fi
release_dir=${1:-"$root/releases"}
mkdir -p "$release_dir"
release_dir=$(cd "$release_dir" && pwd -P)
candidate="$release_dir/$revision"
if [[ -e "$candidate" ]]; then
    printf 'Candidate already staged at %s\n' "$candidate" >&2
    exit 2
fi
stage=$(mktemp -d "$release_dir/.staging-XXXXXXXX")
trap 'rm -rf -- "$stage"' EXIT
cp -a install "$stage/install"
cp -a docs "$stage/docs"
install -m 0755 tools/run_field.sh "$stage/run"
cp -a tools/field_services "$stage/service"
cp -a tools/p2_field "$stage/field-test"
cp -a tools/stall_view "$stage/field-test/stall-view"
test -f "$stage/install/share/slicer_perception/config/self-body.yaml"
mkdir "$stage/calibration"
ln -s ../install/share/slicer_perception/config/self-body.yaml "$stage/calibration/self-body.yaml"
/usr/bin/python3 - "$stage" "$revision" "$candidate" <<'PY'
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import shlex
import subprocess
import sys

import yaml

stage, revision = Path(sys.argv[1]), sys.argv[2]
field_guide = stage / "docs/DEC04_FIELD_TEST.md"
if field_guide.is_file():
    field_guide.write_text(field_guide.read_text().replace("<本次候选绝对路径>", shlex.quote(sys.argv[3])))
spec = yaml.safe_load(Path("dependencies.repos").read_text())["repositories"]
hardware_repo = "deps/slicer_ugv_hardware"
hardware_revision = spec[hardware_repo]["version"]
firmware_dir = stage / "firmware/c30d-v1.10"
firmware_dir.mkdir(parents=True)
for name in ("firmware.bin", "manifest.json"):
    artifact = subprocess.check_output([
        "git", "-C", hardware_repo, "show", f"{hardware_revision}:Firmware/v1.10/bin/{name}",
    ])
    (firmware_dir / name).write_bytes(artifact)

configs = {}
for path in sorted((stage / "install/share").glob("slicer_*/config/*")):
    if path.is_file():
        configs[str(path.relative_to(stage / "install"))] = hashlib.sha256(path.read_bytes()).hexdigest()
record = {
    "source_revision": revision,
    "dependencies": spec,
    "c30d_firmware_manifest": "firmware/c30d-v1.10/manifest.json",
    "installed_config_sha256": configs,
    "staged_at_utc": datetime.now(timezone.utc).isoformat(),
    "release_class": "field candidate",
}
(stage / "release.json").write_text(json.dumps(record, indent=2) + "\n")
PY
mv -T -- "$stage" "$candidate"
printf '%s\n' "$candidate"
