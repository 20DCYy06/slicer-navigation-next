"""One restartable native optimizer comparison. Inputs must stay frozen in this directory."""
import argparse
from pathlib import Path
import subprocess
from audit import WINDOWS, POLICIES, LAB, CHECKS, field, contrast

parser=argparse.ArgumentParser()
parser.add_argument('site', type=Path)
parser.add_argument('data', type=Path)
parser.add_argument('--grids',action='store_true')
args=parser.parse_args()
d=args.data
field(args.site,d)
target=d/'grid' if args.grids else d
target.mkdir(exist_ok=True)
for key,end in (dict(WINDOWS,**LAB) if args.grids else WINDOWS).items():
    extra=['--grids',str(d/(key+'.grids.gz'))] if args.grids else []
    for v, opts in (CHECKS if args.grids else POLICIES).items():
        dest=target/(key+'-'+v+'.csv')
        if dest.exists():
            continue
        tmp=dest.with_suffix('.csv.partial')
        with tmp.open('w') as f:
            subprocess.run([str(d/'replay'),str(d/(key+'.json')),str(d/(key+'.bin')),
                            '--end',str(end),*opts,*extra],stdout=f,check=True)
        tmp.replace(dest)
contrast(d,args.grids)
