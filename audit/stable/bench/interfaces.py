"""Compare installed ROS signatures in separate interpreters without touching a master."""
import importlib
import inspect
import json
import sys
from pathlib import Path

prefix = Path(sys.argv[1]).resolve()
records = {}
for parent in sorted((prefix/'lib/python3/dist-packages').glob('slicer_*')):
    for part in ('msg','srv'):
        if (parent/part/'__init__.py').exists():
            module = importlib.import_module(f'{parent.name}.{part}')
            assert str(Path(module.__file__).resolve()).startswith(str(prefix) + '/')
            for name, obj in inspect.getmembers(module, inspect.isclass):
                if not hasattr(obj,'_md5sum') or not obj._type.startswith(parent.name + '/'):
                    continue
                records[obj._type] = obj._md5sum
for key in ['NavigateToPointAction','NavigateDirectAction','BaseGoAction','BaseTurnAction',
            'NavigationAuthority','Control','MapToWgs84','UgvStatus','Servo','NavigationVelocity']:
    assert 'slicer_interfaces/' + key in records, key
assert len(records) >= 34
print(json.dumps(records, sort_keys=True, indent=2))
