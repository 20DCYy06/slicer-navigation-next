"""Split the archived TEB solves by the direction of the target at input time."""
from collections import Counter
import csv
import gzip
import math
from pathlib import Path
from statistics import median


def report(root):
    inputs = [line.split() for line in gzip.open(root / 'terminal.in.gz', 'rt')]
    groups = []
    behind = Counter()
    for row in inputs:
        x, y, yaw = map(float, row[2:5])
        dx, dy = float(row[-2]) - x, float(row[-1]) - y
        if dx * math.cos(yaw) + dy * math.sin(yaw) < 0.:
            groups.append('behind')
            behind[row[0]] += 1
        else:
            groups.append('near' if math.hypot(dx, dy) < .4 else 'far')
    print('behind', dict(behind))
    print('source,method,group,n,over90,reverse,below_min,turn_rad,time_s')
    for name in ('terminal', 'terminal-inherit'):
        with gzip.open(root / (name + '.csv.gz'), 'rt') as src:
            rows = [r for r in csv.DictReader(src) if r['case'].startswith('raw_')]
        for method in ('last', 'prefix'):
            trials = [r for r in rows if r['method'] == method]
            assert len(inputs) == len(trials)
            for original, result in zip(inputs, trials):
                assert result['case'] == 'raw_' + original[0]
                assert abs(float(result['t']) - float(original[1])) < 1e-5
                assert result['ok'] == '1'
            for group in ('all', 'far', 'near', 'behind'):
                sample = [r for g, r in zip(groups, trials) if group in ('all', g)]
                print(name, method, group, len(sample),
                      sum(abs(float(r['error_deg'])) > 90. for r in sample),
                      sum(float(r['vx']) < -.01 for r in sample),
                      sum(float(r['vx']) < .0175 for r in sample),
                      round(median(float(r['turn']) for r in sample), 3),
                      round(median(float(r['time']) for r in sample), 3), sep=',')


if __name__ == '__main__':
    report(Path(__file__).resolve().parent)
