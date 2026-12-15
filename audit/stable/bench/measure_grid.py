"""Decode full-sized /move_base grids and compare cell semantics and Guard results offline."""
from io import BytesIO
import json,sys,time,gc
import numpy as np
from nav_msgs.msg import OccupancyGrid
from rospy.numpy_msg import numpy_msg
from slicer_base.motion_guard import MotionGuard, MotionLimits
import yaml
from pathlib import Path
def timings(f,n):
    a=[]
    f()
    for _ in range(n):
        t=time.perf_counter()
        result=f()
        a.append((time.perf_counter()-t)*1000)
    return list(np.round(np.percentile(a,[50,95]),3))
def main(motion):
    limits=MotionLimits(motion)
    guard=MotionGuard(limits)
    records=[]
    for width,res in [(1400,.10),(900,.05)]:
        new=numpy_msg(OccupancyGrid)
        original=new()
        original.info.width=original.info.height=width
        original.info.resolution=res
        original.header.frame_id='map' if width==1400 else 'odom'
        original.info.origin.position.x=original.info.origin.position.y=-width*res/2
        original.info.origin.orientation.w=1
        original.data=np.zeros(width**2,dtype=np.int8)
        original.data[0:102]=np.arange(-1,101)
        original.data[width:width*2:2]=-1
        original.data[2*width:width*3]=100
        buf=BytesIO()
        original.serialize(buf);raw=buf.getvalue()
        decode=lambda cls:cls().deserialize(raw)
        old=decode(OccupancyGrid)
        converted=decode(new)
        view=memoryview(converted.data)
        assert old._type==converted._type and old._md5sum==converted._md5sum
        assert old.info==converted.info and old.header==converted.header
        assert view.readonly and view.format=='b'
        assert np.array_equal(old.data,converted.data)
        assert all(old.data[i]==view[i] for i in range(len(view)))
        rec=dict(width=width,bytes=len(raw),original_ms=timings(lambda:decode(OccupancyGrid),30),numpy_ms=timings(lambda:decode(new),80))
        if width==900:
            grid=dict(origin=(-width*res/2,-width*res/2,0.),width=width,height=width,resolution=res)
            def run(data):
                grid['data']=data
                return [guard.command((.50,.1),(.50,.1),.05,(x,y,0.),(.50,0.,.1),grid,1.)for x,y in [(0.,0.),(-22.2,-22.45),(-22.22,-22.28),(-22.2,-22.51)]]
            orig=run(old.data)
            assert run(view)==orig==run(converted.data)
            rec.update(tuple_guard=timings(lambda:run(old.data),18),array_guard=timings(lambda:run(converted.data),18),view_guard=timings(lambda:run(view),18))
        records.append(rec)
    print(json.dumps(records,indent=1))
if __name__=='__main__':main(yaml.safe_load(Path(sys.argv[1]).read_text()))
