"""Compare identical simulated Guard inputs, including each traced stop."""
import importlib.util, json, math, sys, time
from pathlib import Path
import numpy as np
import yaml
from slicer_base import motion_guard as ref

def load_variant(path):
    spec = importlib.util.spec_from_file_location('slicer_base.probe', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod

def sample(mod, guard, args):
    trace = mod.GuardTrace()
    wall, cpu = time.perf_counter_ns(), time.thread_time_ns()
    decision = guard.command(*args, trace)
    t = (time.thread_time_ns()-cpu, time.perf_counter_ns()-wall)
    checks = [(k,c.motion_type,c.twist,c.distance_m,c.braking_distance_m,c.cause,
               c.stop_time_s,c.end,[c.pose_at(c.end*q) for q in (0.,.25,.5,.75,1.)])
              for k,c in trace.checks.items()]
    return t, (decision, trace.trigger, checks)

def summarize(rows, alt):
    count, empty, hard = 0, 0, 0
    times = []
    for d in rows:
        data = [json.loads(line) for line in (d/'mux-times.jsonl').open()]
        limits = yaml.safe_load((d/'motion-ready.yaml').read_text())
        pair = [(m,m.MotionGuard(m.MotionLimits(limits))) for m in (ref, alt)]
        radius = max(math.hypot(*p) for p in limits['footprint'])
        with (d/'mux-grids.bin').open('rb') as grids:
            for i, q in enumerate(data):
                k,u,p,dt,x,v,o,r,w,h,result = q[5:]
                if k < 0: continue
                grids.seek(k)
                a = np.fromfile(grids, dtype='i1', count=w*h)
                grid = dict(width=w, height=h, origin=o, resolution=r, data=memoryview(a),
                            unsigned=a.view('u1').reshape(h,w))
                args = tuple(u),tuple(p),dt,tuple(x),tuple(v),grid,1.
                out = [sample(*pair[j],args) for j in (0,1)] if i%2 else [sample(*pair[j],args) for j in (1,0)][::-1]
                assert json.loads(json.dumps(out[0][1][0]))==result and out[0][1]==out[1][1], (d,i)
                times.append([*out[0][0], *out[1][0]])
                hard += bool(result[1])
                for check in out[0][1][2]:
                    count+=1
                    # Sampling for coarse diagnostic only. The fast path must
                    # use all integration samples, not just these five.
                    px,py,_=zip(*check[-1])
                    m=radius+r
                    x0,x1=math.floor((min(px)-o[0]-m)/r),math.floor((max(px)-o[0]+m)/r)
                    y0,y1=math.floor((min(py)-o[1]-m)/r),math.floor((max(py)-o[1]+m)/r)
                    empty+=int(0<=x0<=x1<w and 0<=y0<=y1<h and grid['unsigned'][y0:y1+1,x0:x1+1].max()<100)
    assert times
    return dict(inputs=len(times), hard_stops=hard, sweeps=count, coarse_open=empty,
                columns=['ref_cpu','ref_elapsed','candidate_cpu','candidate_elapsed'],
                p50_p95_p99_ms=np.round(np.percentile(np.array(times)*1e-6,[50,95,99],axis=0),3).tolist())
if __name__=='__main__':
    print(json.dumps(summarize([Path(x) for x in sys.argv[2:]], load_variant(sys.argv[1])),indent=2))
