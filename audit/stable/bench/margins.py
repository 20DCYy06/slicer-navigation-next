"""Historical straight stopping distance vs nominal sweep at 20 Hz. Units are SI."""
import csv
import json
from pathlib import Path
import sys

def examine(field, report):
    with field.open() as data:
        for r in csv.DictReader(data):
            if r['brake_method'] == 'hold':
                yield ('hold', r['recording'], r['event'], r['initial_steady'],
                       float(r['pre_mcu_v']), float(r['coast_arc_m']), float(r['coast_net_m']))
    for key, run in json.loads(report.read_text()).items():
        for s in run['stops']:
            yield ('command', key, s['at'], 'unknown', s['initial_v'],
                   s['wheel_integral_m'], s['lio_net_m'])

def main():
    out = csv.writer(sys.stdout)
    out.writerow(['class','recording','event','steady','mcu_v','distance','lio_net',
                  'guard45_remaining','guard30_remaining','guard45_remaining_after_0.2s',
                  'guard30_remaining_after_0.2s'])
    for kind, recording, event, steady, v, distance, net in examine(*map(Path,sys.argv[1:])):
        remaining = [round(v * (.25 + .05 - delay) + v*v/(2*a) - distance, 5)
                     for delay in (0, .20) for a in (.45, .30)]
        out.writerow([kind, Path(recording).name, event, steady, v, round(distance,5),
                      round(net,5) if net is not None else None, *remaining])

if __name__ == '__main__':
    main()
