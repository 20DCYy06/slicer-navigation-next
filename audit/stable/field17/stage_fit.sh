#!/usr/bin/env bash
# Package a tested Python/launch overlay of the exact field build without
# rebuilding FAST-LIO on a vehicle. Does not install units or select current.
set -euo pipefail
base=eb7858d5803aebb3dd0946ddd89c1e945faf9b08
old=$(realpath -e "$1")
new=$(realpath -e "$2")
prev="$old/releases/$base/install"
cd "$new"
test "$old" != "$new"
test "$(git -C "$old" rev-parse HEAD)" = "$base"
test "$(<"$prev/.slicer-candidate-revision")" = "$base"
test -z "$(git status --porcelain)"
git merge-base --is-ancestor "$base" HEAD
rev=$(git rev-parse HEAD)
test ! -e "releases/$rev"
test ! -e install/.slicer-candidate-revision
test ! -L install
test "$(git branch --show-current)" = research/field-fit-1217
mkdir -p deps
if [[ ! -e deps/slicer_ugv_hardware ]]; then
    ln -s "$old/deps/slicer_ugv_hardware" deps/slicer_ugv_hardware
fi
python3 -B - "$prev" "$base" <<'PY'
import json
import hashlib
from pathlib import Path
import subprocess
import sys
import yaml

prev = Path(sys.argv[1])
base = sys.argv[2]
info = json.loads((prev.parent/'release.json').read_text())
def require(ok, msg):
    if not ok:
        sys.exit(str(msg))

def git(*args):
    return subprocess.check_output(['git',*args])

require(info['source_revision']==base, 'wrong native revision')
require(info['dependencies']==yaml.safe_load(Path('dependencies.repos').read_text())['repositories'],
        'dependencies changed, use build_candidate.sh')
for path,digest in info['installed_config_sha256'].items():
    require(hashlib.sha256((prev/path).read_bytes()).hexdigest()==digest, path)
allowed = {
    'slicer_navigation/src/slicer_navigation/observed_space.py',
    'slicer_navigation/scripts/navigate_server.py',
    'slicer_operator_ui/scripts/operator_ui.py',
    'slicer_localization/src/slicer_localization/geographic_node.py',
    'slicer_localization/src/slicer_localization/geographic_client.py',
    'slicer_bringup/launch/field_base.launch',
    'slicer_bringup/launch/field_localization.launch',
    'slicer_localization/launch/localization.launch',
    'slicer_navigation/launch/navigation.launch',
}
other = {'tools/field_services/run_unit','tests/test_first_wgs84.py',
         'tests/check_first_wgs84_ros.py','tests/test_operator_ui.py'}
changed = set(git('diff','--name-only',base,'HEAD').decode().splitlines())
require(changed == {'src/'+x for x in allowed} | other,
        'source delta changed, review and use the standard build')
overlay = {}
for src in allowed:
    package,kind = src.split('/')[:2]
    parent = {'scripts':'lib/'+package, 'src':'lib/python3/dist-packages/'+package,
              'launch':'share/'+package+'/launch'}[kind]
    dest = parent+'/'+Path(src).name
    require(git('show',base+':src/'+src)==(prev/dest).read_bytes(), src)
    overlay[dest] = git('show','HEAD:src/'+src)

def files(root):
    result = {}
    for path in root.rglob('*'):
        require(not path.is_symlink(), path)
        if path.is_file() and path.name!='.slicer-candidate-revision':
            result[path.relative_to(root).as_posix()] = path
    return result

native, candidate = files(prev), files(Path('install'))
require(native.keys() == candidate.keys() and set(overlay) <= set(native), 'install inventory mismatch')
for path,old in native.items():
    new = candidate[path]
    require(old.stat().st_mode == new.stat().st_mode, str(new)+' mode')
    require(new.read_bytes()==(overlay[path] if path in overlay else old.read_bytes()), new)
print('Verified',len(native),'installed files against native build and Git, overlays:',len(overlay))
PY
test "$rev" = "$(git rev-parse HEAD)"
test -z "$(git status --porcelain)"
printf '%s\n' "$rev" > install/.slicer-candidate-revision
bash tools/stage_candidate.sh
cmp tools/field_services/run_unit "releases/$rev/service/run_unit"
diff -qr install "releases/$rev/install"
diff -qr "$old/releases/$base/firmware" "releases/$rev/firmware"
