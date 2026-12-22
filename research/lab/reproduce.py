"""One restartable native optimizer comparison. Inputs must stay frozen in this directory."""
import argparse
from pathlib import Path
import subprocess
from audit import WINDOWS, POLICIES, field, contrast

parser=argparse.ArgumentParser()
parser.add_argument('site', type=Path)
parser.add_argument('data', type=Path)
args=parser.parse_args()
d=args.data
field(args.site,d)
for key,end in WINDOWS.items():
    for v, opts in POLICIES.items():
        dest=d/(key+'-'+v+'.csv')
        if dest.exists():
            continue
        tmp=dest.with_suffix('.csv.partial')
        with tmp.open('w') as f:
            subprocess.run([str(d/'replay'),str(d/(key+'.json')),str(d/(key+'.bin')),
                            '--end',str(end),*opts],stdout=f,check=True)
        tmp.replace(dest)
contrast(d)
