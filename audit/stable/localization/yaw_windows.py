"""Compare dual-antenna increments to two independent rate streams. No absolute fixes in output."""
import json
import sys
from pathlib import Path
import numpy as np


def describe(a):
    if not len(a):
        return None
    return dict(n=len(a), bias=np.mean(a), rms=np.sqrt(np.mean(a*a)),
                abs_p95=np.quantile(abs(a), .95), abs_max=abs(a).max())


def run(path):
    rows = {key: [] for key in 'YLB'}
    with path.open() as src:
        for line in src:
            t, k, x, y, a, xx, yy, aa, xy, lag = line.split()
            if k in rows:
                rows[k].append((float(t), float(a), float(aa)))
    h, y, vy = np.array(rows['Y']).T
    mid, w, vw = np.array(rows['L']).T
    b, rate, _ = np.array(rows['B']).T
    # lio_projector stamps each mean rate at the middle of the interval.
    dt = .0007 / np.sqrt(vw)
    left, right = mid - dt/2, mid + dt/2
    gap = left[1:] - right[:-1]
    assert abs(gap).max() < .000001 and np.diff(b).max() < .15
    assert np.diff(h).min() > 0 and np.diff(b).min() > 0
    mcu = np.r_[0., np.cumsum(np.diff(b)*(rate[1:]+rate[:-1])/2)]
    times = np.r_[left[0], right]
    delta = np.r_[0., np.cumsum(w*dt)]
    rotation = np.r_[0., np.cumsum(abs(w)*dt)]
    result = {}
    for length in (1,5,10):
        # One disjoint pair per interval, no interpolated GNSS heading.
        starts = np.arange(1., h[-1] - length + .000001, length)
        ends = starts + length
        i, j = [np.minimum(len(h)-1, np.searchsorted(h, t)) for t in (starts, ends)]
        ok = ((h[i]-starts <= .2) & (h[j]-ends <= .2) &
              (h[i] >= max(b[0], left[0])) & (h[j] <= min(b[-1], right[-1])))
        i, j = i[ok], j[ok]
        def diff(t, a):
            return np.interp(h[j], t, a) - np.interp(h[i], t, a)
        def angle(d):
            return np.rad2deg(np.arctan2(np.sin(d), np.cos(d)))
        lio, chassis = diff(times, delta), diff(b, mcu)
        moving = diff(times, rotation) >= np.deg2rad(30)
        lidar_err = angle(lio - (y[j]-y[i]))
        body_err = angle(chassis - (y[j]-y[i]))
        result[length] = dict(slots=len(starts), paired=len(i), lio=describe(lidar_err),
                              body=describe(body_err), body_lio=describe(angle(chassis-lio)),
                              turning_lio=describe(lidar_err[moving]), turning_body=describe(body_err[moving]),
                              antenna_pair_sigma_rms_deg=np.rad2deg(np.sqrt(np.mean(vy[i]+vy[j]))),
                              default_process_sigma_deg=np.rad2deg(np.sqrt(.06*length)),
                              worst_lio_window_start_s=h[i[np.argmax(abs(lidar_err))]])
    return result


if __name__ == '__main__':
    summary = {Path(f).stem.split('T')[-1][:6]: run(Path(f)) for f in sys.argv[1:]}
    print(json.dumps(summary, indent=2, allow_nan=False))
