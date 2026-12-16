#!/bin/bash
# Stage into a fresh directory. No ROS master, hardware or field services involved.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd -P)
src=$(realpath "${1:?A directory}")
dst=${2:?new B directory}
explore=$(realpath "${3:?hrnr/m-explore checkout}")
mature=$(realpath "$here/../../../research/mature_navigation")
test ! -e "$dst"
test "$(git -C "$explore" rev-parse HEAD)" = 712bdd41027b645c9c876a4c0071478f090825ea
(cd "$src"; echo '794bf1dde8f247fad85f2538a483a42d3b6e19bf65fa68a70ae78f10d8f8d919  SHA256SUMS' | sha256sum -c -; sha256sum --quiet -c SHA256SUMS)
(cd "$mature"; sha256sum -c "$here/native.sha256")
mkdir -m 700 "$dst"
cd "$dst"
cp -a "$src"/{env,run,session.py,observe.py,record.py,field-ui.patch,a.launch,release} .
cp "$explore/LICENSE" LICENSE.m-explore
cp "$here/README.md" "$here/navigate.patch" .
patch --batch --fuzz=0 -p1 -d release/install < navigate.patch
nav=release/install/lib/slicer_navigation
mkdir -p "$nav/build"
cp "$mature/build/libfrontiers.so" "$nav/build"
cp "$here/observations.py" "$mature/mission.py" "$nav"
sed -i 's/研究 A/研究 B/g' release/install/lib/slicer_operator_ui/operator_ui.py
sed -i "s/\['a'\],\['a','--rtk'\]/['b']/;s/start('--rtk' in args)/start(False)/;s/a \[--rtk\]/b/;s/A 版/B 版/" session.py
sed -i "s@'/livox/lidar'@'/scan_front', '/livox/lidar'@" record.py
python3 - <<'PY'
from pathlib import Path
import json,hashlib,datetime
def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()
p=Path('release/release.json')
r=json.loads(p.read_text())
r['release_class']='Field B · observed approaches'
r['approach_sha256']={name:sha(name) for name in ['navigate.patch','release/install/lib/slicer_navigation/observations.py','release/install/lib/slicer_navigation/mission.py','release/install/lib/slicer_navigation/build/libfrontiers.so']}
r['dependencies']['hrnr/m-explore']='712bdd41027b645c9c876a4c0071478f090825ea'
r['staged_at_utc']=datetime.datetime.now(datetime.timezone.utc).isoformat()
config='share/slicer_navigation/config/planner.yaml'
r['installed_config_sha256'][config]=sha('release/install/'+config)
p.write_text(json.dumps(r,indent=2)+'\n')
tag='B-'+hashlib.sha256(json.dumps(r['approach_sha256'],sort_keys=True).encode()).hexdigest()[:12]
Path('release/install/.slicer-candidate-revision').write_text(r['source_revision']+'-'+tag+'\n')
print(tag)
PY
sha256sum run env session.py observe.py record.py a.launch field-ui.patch navigate.patch LICENSE.m-explore > SHA256SUMS
find release -type f -print0 | LC_ALL=C sort -z | xargs -0 sha256sum >> SHA256SUMS
sha256sum -c --quiet SHA256SUMS
sha256sum SHA256SUMS
