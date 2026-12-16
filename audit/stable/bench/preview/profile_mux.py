"""Insert timing and input capture into a private copy of the simulated Mux."""
from pathlib import Path
import os
src = Path(os.environ['CR'])/'install/lib/slicer_base/velocity_mux.py'
s = src.read_text()
begin = '    def command(self, requested, previous, dt, trace=None):'
where = '        return self.motion.command(requested, previous, dt, pose, lio_sample[-1], grid, grid_stamp, trace)'
assert s.count(begin) == 1 and s.count(where) == 1
s = s.replace(begin, begin+"""
        start_wall, start_cpu = time.perf_counter(), time.thread_time()
        counts = tuple(x["collections"] for x in gc.get_stats())""")
s = s.replace(where, """
        ready = time.perf_counter()
        result = self.motion.command(requested, previous, dt, pose, lio_sample[-1], grid, grid_stamp, trace)
        finish, cpu = time.perf_counter(), time.thread_time()
        delta = [x['collections']-n for x,n in zip(gc.get_stats(),counts)]
        keep = not hasattr(self,'record_seq') or self.record_seq % 4 == 0 or bool(result[1]) or finish-start_wall > .05
        if keep:
            i = grids.tell()
            grids.write(grid['data'])
        else:
            i = -1
        timings.write(json.dumps([start_wall, ready-start_wall,finish-ready,cpu-start_cpu,delta,i,requested,previous,dt,pose,lio_sample[-1],grid['origin'],grid['resolution'],grid['width'],grid['height'],result])+'\\n')
        self.record_seq = getattr(self,'record_seq',0)+1
        return result""")
s = s.replace('if __name__ == "__main__":', '''if __name__ == "__main__":
    import gc, os, json
    assert os.environ['ROS_MASTER_URI'].rstrip('/') == 'http://127.0.0.1:12130' and not Path('/dev/c30d').exists()
    dest = Path(os.environ['ST_RESULT'])
    timings = open(dest/'mux-times.jsonl','x',buffering=1)
    grids = open(dest/'mux-grids.bin','xb')''')
out = Path('capture_mux.py')
compile(s, str(out),'exec')
out.write_text(s)
out.chmod(0o755)
