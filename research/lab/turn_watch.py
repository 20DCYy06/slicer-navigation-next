"""Controller-independent stopped-turn checks. No ROS nodes or live topics."""
import argparse
from collections import deque
import math
from pathlib import Path
import runpy
import sys


def check(script):
    sys.path.insert(0, str(script.resolve().parent))
    ns=runpy.run_path(str(script))
    def trips(path):
        spin,loop=deque(),deque()
        for index,(x,y,degrees) in enumerate(path):
            theta=math.remainder(math.radians(175+degrees),math.tau)
            now=10+index/10
            if (ns['observe_spin'](spin,now,(x,y,theta)) or
                    ns['observe_loop'](loop,now,(x,y,theta))):
                return index
        return None
    for sign in (-1,1):
        assert trips((0,0,sign*min(i*2.5,180)) for i in range(100)) is None, 'legitimate half-turn'
        trigger=trips((0,0,sign*i*2.5) for i in range(144))
        assert trigger is not None and 72<trigger<144, 'sustained spin'
    assert trips((0,0,2.5*min(i,50-i)) for i in range(51)) is not None, 'oscillation'
    assert trips((.65*math.cos(i*.055),.65*math.sin(i*.055),math.degrees(i*.055))
                 for i in range(96)) is not None, 'small circle'
    assert trips((.65*math.cos(min(i*.045,math.pi))-max(0,i-70)*.04,
                  .65*math.sin(min(i*.045,math.pi)),math.degrees(min(i*.045,math.pi)))
                 for i in range(105)) is None, 'hairpin'
    print('OK',script)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('script',type=Path)
    check(p.parse_args().script)
